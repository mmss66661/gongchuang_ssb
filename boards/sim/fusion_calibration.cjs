'use strict';

const fs = require('node:fs');
const path = require('node:path');
const { gunzipSync } = require('node:zlib');
const K = require('./motion.js');
const field = require('./field.js');

global.window ??= {};
require('./assembly.js');
require('./rear.js');

function header(name) {
    const source = fs.readFileSync(path.join(__dirname, '../../Core/Inc', name), 'utf8');
    return key => {
        const match = source.match(new RegExp(`^#define\\s+${key}\\s+\\(?(-?\\d+(?:\\.\\d+)?)`, 'm'));
        if (!match) throw new Error(`缺少数值参数 ${key}`);
        return Number(match[1]);
    };
}

function meshHeights(assembly, toHeight) {
    const bytes = gunzipSync(Buffer.from(assembly.mesh, 'base64'));
    let offset = 0;
    const heights = {};
    for (const [node, , vertices, triangles] of assembly.parts) {
        const bounds = heights[node] ??= { min: Infinity, max: -Infinity };
        const originY = assembly.origins?.[node]?.[1] ?? 0;
        for (let i = 0; i < vertices; ++i, offset += 6) {
            const x = bytes.readInt16LE(offset) / 64;
            const y = bytes.readInt16LE(offset + 2) / 64;
            const h = toHeight(node, x, y, originY);
            bounds.min = Math.min(bounds.min, h);
            bounds.max = Math.max(bounds.max, h);
        }
        offset += triangles * 6;
    }
    if (offset !== bytes.length) throw new Error('装配网格长度不符');
    return heights;
}

function axis(from, to, margin, perRev, counts, pulses, anchorPhase, anchorMm) {
    const mmAt = phase => anchorMm + (phase - anchorPhase) * perRev / counts;
    const phaseAt = mm => Math.round(anchorPhase + (mm - anchorMm) * counts / perRev);
    const soft = [from + margin, to - margin];
    return {
        phaseAt,
        data: {
            phase: [from, to], softPhase: soft, mmPerRev: perRev, mmPerPulse: perRev / pulses,
            phaseZeroMm: mmAt(0), softMm: soft.map(mmAt).sort((a, b) => a - b),
            hardTravelMm: Math.abs(mmAt(to) - mmAt(from)),
            softTravelMm: Math.abs(mmAt(soft[1]) - mmAt(soft[0]))
        }
    };
}

function missionReach(softRadius, minBase, maxBase, ringHeight) {
    const [minRadius, maxRadius] = softRadius;
    const ringSpacing = Math.abs(field.ring('rough', 1)[0] - field.ring('rough', 2)[0]);
    const ringPark = 340;
    const rawPark = 300;
    const discRadius = field.dims.pcd / 2;
    const angleAt = radius => {
        const cosine = (rawPark ** 2 + discRadius ** 2 - radius ** 2) / (2 * rawPark * discRadius);
        return Math.acos(Math.max(-1, Math.min(1, cosine))) / K.rad;
    };
    const near = Math.abs(rawPark - discRadius);
    const far = rawPark + discRadius;
    const angleRange = maxRadius < near || minRadius > far ? null : [angleAt(minRadius), angleAt(maxRadius)];
    const ringSideRadius = Math.hypot(ringPark, ringSpacing);
    const sideMaxFront = maxRadius >= ringSpacing ? Math.sqrt(maxRadius ** 2 - ringSpacing ** 2) : null;
    const heightError = base => Math.max(minBase - base, base - maxBase, 0);
    return {
        transferBaseMm: [minBase, maxBase],
        raw: {
            parkMm: rawPark, radiusMm: [near, far], absAngleFromNearestDeg: angleRange,
            heightErrorMm: [80, 90, 100].map(heightError)
        },
        rings: {
            parkMm: ringPark, spacingMm: ringSpacing, sideRadiusMm: ringSideRadius,
            sideMaxFrontMm: sideMaxFront, centerMinFrontMm: minRadius,
            singleStopPossible: maxRadius ** 2 - minRadius ** 2 >= ringSpacing ** 2,
            planeHeightErrorMm: heightError(ringHeight),
            stackHeightErrorMm: heightError(ringHeight + field.dims.height)
        }
    };
}

function calculate() {
    const arm = header('arm_config.h');
    const geo = header('mechanism_geometry.h');
    const zdt = header('zdt_stepper.h');
    const counts = zdt('ZDT_POSITION_COUNTS_PER_REV');
    const pulses = zdt('ZDT_PULSES_PER_REVOLUTION');
    const margin = arm('ARM_LIMIT_MARGIN');
    const side = geo('GEO_TIP_SIDE_MM');
    const grip = geo('GEO_CAD_GRIP_ABOVE_BASE_MM');
    const toProjection = radius => Math.sqrt(radius ** 2 - side ** 2);
    const [left, front] = K.slot(0, 0);
    const radius = Math.hypot(front, left);
    const projection = toProjection(radius);
    const heading = Math.atan2(left, front) - Math.atan2(side, projection);
    // 照片参考为车右 −90° 对应达妙 +90°。
    const ratio = arm('ARM_YAW_RATIO');
    const frontFeedback = 90 + 90 * ratio;
    const oldHeading = (arm('ARM_DROP_YAW_DEG') - frontFeedback) * K.rad / ratio;
    const [trayLeft, , trayFront] = window.assembly.origins.tray;
    const trayLineDistance = Math.abs(-trayFront * Math.sin(oldHeading) + trayLeft * Math.cos(oldHeading) - side);

    // 与三维场景共用料盘耳片和落地基准。抓点用闭合爪内弧的参考高度。
    const groundOffset = 4.81;
    const floor = K.cfg.cupFloor + groundOffset;
    const x = axis(arm('ARM_X_EXTEND_PHASE'), arm('ARM_X_RETRACT_PHASE'), margin,
        -Math.PI * geo('GEO_X_MODULE_MM') * geo('GEO_X_TEETH'), counts, pulses, arm('ARM_HOME_X'), projection);
    const z = axis(arm('ARM_Z_BOTTOM_PHASE'), counts + arm('ARM_Z_TOP_PHASE'), margin,
        geo('GEO_Z_PITCH_MM') * geo('GEO_Z_TEETH'), counts, pulses, arm('ARM_HOME_Z'), floor + grip);
    // 软限位附近的整毫米候选点，只用于评估垂直净空。
    const parkRadius = arm('ARM_PARK_RADIUS_MM');
    const clearGripHeight = arm('ARM_CLEAR_Z_MM');
    const jawAngle = K.jaw(arm('ARM_GRIP_CLOSE_US')) * K.rad;
    const pivotToJaw = geo('GEO_JAW_OUT_MM') * Math.sin(jawAngle) + geo('GEO_JAW_UP_MM') * Math.cos(jawAngle);
    const liftOffset = clearGripHeight - pivotToJaw - window.assembly.origins.fingerL[1];
    const moving = new Set(['lift', 'pinion', 'slide', 'servoGear', 'fingerL', 'fingerR']);
    const body = meshHeights(window.assembly, (node, vx, vy, originY) => {
        if (moving.has(node)) {
            const angle = node === 'fingerL' ? jawAngle : ['fingerR', 'servoGear'].includes(node) ? -jawAngle : 0;
            return vx * Math.sin(angle) + vy * Math.cos(angle) + originY + liftOffset;
        }
        return vy + originY + groundOffset + (['tray', 'housing', 'shaft', 'horn'].includes(node) ? K.mount.dy : 0);
    });
    const rear = meshHeights(window.rearAssembly, (node, vx, vy) => vy + groundOffset);
    const rigidHeight = Math.max(body.base.max, body.deck.max, body.tray.max, body.housing.max, body.shaft.max,
        body.horn.max, ...Object.entries(rear).filter(([node]) => node !== 'cables').map(([, h]) => h.max));
    const cargoHeight = body.cargo.max - body.cargo.min;
    const cargoBottom = clearGripHeight - grip;
    const movingBottom = Math.min(cargoBottom, ...Array.from(moving, node => body[node].min));
    const ringHeight = field.ring('rough', 1)[2];
    const ringStroke = floor - ringHeight;
    const softRadius = x.data.softMm.map(projectionMm => Math.hypot(projectionMm, side));
    const softBase = z.data.softMm.map(height => height - grip);

    return {
        x: { ...x.data, softRadiusMm: softRadius },
        z: { ...z.data, softObjectBottomMm: softBase },
        mission: missionReach(softRadius, softBase[0], Math.min(softBase[1], cargoBottom), ringHeight),
        tray: {
            frontMm: front, leftMm: left, floorMm: floor, gripMm: floor + grip, radiusMm: radius,
            headingDeg: heading / K.rad, feedbackDeg: frontFeedback + ratio * heading / K.rad,
            legacyLineMissMm: trayLineDistance - geo('GEO_TRAY_RADIUS_MM'), rimMm: body.tray.max
        },
        transport: {
            parkRadiusMm: parkRadius, gripHeightMm: clearGripHeight, cargoBottomMm: cargoBottom,
            xPhase: x.phaseAt(toProjection(parkRadius)), zPhase: z.phaseAt(clearGripHeight) % counts,
            emptyTrayRigidGapMm: movingBottom - rigidHeight,
            cableVerticalGapMm: movingBottom - rear.cables.max,
            occupiedSlotVerticalGapMm: cargoBottom - (floor + cargoHeight)
        },
        ring: { heightMm: ringHeight, requiredZStrokeMm: ringStroke, missingSoftTravelMm: ringStroke - z.data.softTravelMm }
    };
}

if (require.main === module) console.log(JSON.stringify(calculate(), null, 2));
module.exports = calculate;
