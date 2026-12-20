#include "kinematics.h"
#include "robot_config.h"
#include <math.h>

#define RAD (GEO_PI / 180.0f)

static bool Finite3(float x, float y, float z)
{
    return isfinite(x) && isfinite(y) && isfinite(z);
}

static bool WheelFactors(float *side, float *turn)
{
    if (!(ROBOT_WHEELBASE_MM > 0 && ROBOT_TRACK_MM > 0 && ROBOT_STRAFE_GAIN > 0 &&
          ROBOT_ROLLER_DEG > 0 && ROBOT_ROLLER_DEG < 90)) return false;
    /* 辊轴与轮轴的夹角。侧滑增益只补偿平移，不叠加到原地转向。 */
    float k = 1.0f / tanf(ROBOT_ROLLER_DEG * RAD);
    *side = k * ROBOT_STRAFE_GAIN;
    *turn = 0.5f * (ROBOT_TRACK_MM + k * ROBOT_WHEELBASE_MM) * RAD * ROBOT_TURN_GAIN;
    return isfinite(*side) && isfinite(*turn) && *side > 0 && *turn > 0;
}

float Kin_MotorRevPerMm(void)
{
    if (!(ROBOT_GEAR_RATIO > 0 && ROBOT_WHEEL_DIAMETER_MM > 0)) return NAN;
    return ROBOT_GEAR_RATIO / (GEO_PI * ROBOT_WHEEL_DIAMETER_MM);
}

bool Kin_WheelTravel(BodyMotion body, float w[WHEEL_COUNT])
{
    float side, turn;
    if (!w || !WheelFactors(&side, &turn)) return false;
    float x = body.forwardMm, y = body.leftMm * side, r = body.yawDeg * turn;
    if (!Finite3(x, y, r)) return false;
    w[LEFT_REAR]   = x + y - r;
    w[RIGHT_REAR]  = x - y + r;
    w[LEFT_FRONT]  = x - y - r;
    w[RIGHT_FRONT] = x + y + r;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) if (!isfinite(w[i])) return false;
    return true;
}

bool Kin_BodyMotion(const float w[WHEEL_COUNT], BodyMotion *body)
{
    float side, turn;
    if (!body || !w || !WheelFactors(&side, &turn)) return false;
    const float a = w[LEFT_REAR], b = w[RIGHT_REAR], c = w[LEFT_FRONT], d = w[RIGHT_FRONT];
    BodyMotion out = {(a+b+c+d) / 4, (a-b-c+d) / (4*side), (-a+b-c+d) / (4*turn)};
    if (!Finite3(out.forwardMm, out.leftMm, out.yawDeg)) return false;
    *body = out;
    return true;
}

bool Kin_WheelRpm(BodyMotion speed, float rpm[WHEEL_COUNT], float *scale)
{
    float factor = 60 * Kin_MotorRevPerMm();
    if (!isfinite(factor) || !(ROBOT_DRIVE_MAX_RPM > 0) || !Kin_WheelTravel(speed, rpm))
        return false;
    float peak = 0;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    {
        rpm[i] *= factor;
        if (!isfinite(rpm[i])) return false;
        peak = fmaxf(peak, fabsf(rpm[i]));
    }
    float gain = peak > ROBOT_DRIVE_MAX_RPM ? ROBOT_DRIVE_MAX_RPM / peak : 1;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) rpm[i] *= gain;
    if (scale) *scale = gain;
    return true;
}

bool Kin_FromCounts(const int64_t counts[WHEEL_COUNT], uint32_t cpr, BodyMotion *body)
{
    if (!counts || !cpr) return false;
    float w[WHEEL_COUNT], factor = cpr * Kin_MotorRevPerMm();
    if (!isfinite(factor) || factor <= 0) return false;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) w[i] = (float)counts[i] / factor;
    return Kin_BodyMotion(w, body);
}

bool Kin_Integrate(BodyMotion *world, BodyMotion local)
{
    if (!world) return false;
    float half = local.yawDeg * (RAD * 0.5f);
    float angle = world->yawDeg * RAD + half;
    float k = fabsf(half) < 1e-4f ? 1 : sinf(half) / half;
    float c = cosf(angle) * k, s = sinf(angle) * k;
    BodyMotion p = {world->forwardMm + c * local.forwardMm - s * local.leftMm,
                    world->leftMm + s * local.forwardMm + c * local.leftMm,
                    world->yawDeg + local.yawDeg};
    if (!Finite3(p.forwardMm,p.leftMm,p.yawDeg)) return false;
    *world = p;
    return true;
}

bool Kin_ToParent(BodyMotion frame, KinPoint local, KinPoint *parent)
{
    if (!parent || !Finite3(frame.forwardMm,frame.leftMm,frame.yawDeg)) return false;
    float c = cosf(frame.yawDeg * RAD), s = sinf(frame.yawDeg * RAD);
    KinPoint p = {frame.forwardMm + c*local.xMm - s*local.yMm,
                  frame.leftMm + s*local.xMm + c*local.yMm, local.zMm};
    if (!Finite3(p.xMm,p.yMm,p.zMm)) return false;
    *parent = p;
    return true;
}

bool Kin_ToLocal(BodyMotion frame, KinPoint parent, KinPoint *local)
{
    parent.xMm -= frame.forwardMm;
    parent.yMm -= frame.leftMm;
    return Kin_ToParent((BodyMotion){0,0,-frame.yawDeg}, parent, local);
}

int64_t Kin_PhaseDelta(uint16_t start, uint16_t end, int32_t wraps)
{
    return (int64_t)end - start + (int64_t)wraps * 65536;
}

bool Kin_FitScale(int64_t a, float mmA, int64_t b, float mmB, uint32_t cpr, KinScale *out)
{
    if (!out || !cpr || a == b || !isfinite(mmA) || !isfinite(mmB) || mmA == mmB) return false;
    double delta = (double)b - (double)a;
    if (delta == 0) return false;
    double mmPerCount = ((double)mmB - mmA) / delta;
    KinScale fit = {(float)(mmPerCount * cpr), (float)(mmA - mmPerCount * a)};
    if (!isfinite(fit.mmPerRev) || !isfinite(fit.interceptMm) || fit.mmPerRev == 0) return false;
    *out = fit;
    return true;
}

float Kin_AxisMm(KinScale axis, int64_t counts, uint32_t cpr)
{
    if (!cpr || !isfinite(axis.mmPerRev) || axis.mmPerRev == 0) return NAN;
    return axis.interceptMm + (float)counts * axis.mmPerRev / cpr;
}

float Kin_AxisCounts(KinScale axis, float mm, uint32_t cpr)
{
    if (!cpr || !isfinite(axis.mmPerRev) || axis.mmPerRev == 0) return NAN;
    return (mm - axis.interceptMm) * cpr / axis.mmPerRev;
}

float Kin_Projection(float r, float side)
{
    if (!isfinite(r) || !isfinite(side) || r <= fabsf(side)) return NAN;
    return sqrtf((r - side) * (r + side));
}

bool Kin_ArmForward(KinJoints q, float side, float grip, KinPoint *xyz)
{
    if (!xyz || !(q.extensionMm > 0) || !Finite3(q.extensionMm,q.heightMm,q.yawDeg)) return false;
    float c = cosf(q.yawDeg * RAD), s = sinf(q.yawDeg * RAD);
    KinPoint out = {q.extensionMm * c - side * s, q.extensionMm * s + side * c,
                    q.heightMm - grip};
    if (!Finite3(out.xMm, out.yMm, out.zMm)) return false;
    *xyz = out;
    return true;
}

bool Kin_ArmInverse(KinPoint p, float side, float grip, KinJoints *q)
{
    if (!q || !Finite3(p.xMm,p.yMm,p.zMm)) return false;
    float s = Kin_Projection(hypotf(p.xMm,p.yMm),side);
    if (!isfinite(s)) return false;
    float yaw = (atan2f(p.yMm,p.xMm) - atan2f(side,s)) / RAD;
    KinJoints out = {s, p.zMm + grip, remainderf(yaw, 360.0f)};
    if (!Finite3(out.extensionMm,out.heightMm,out.yawDeg)) return false;
    *q = out;
    return true;
}

bool Kin_AngleBranch(float angle, float previous, float lo, float hi, float *chosen)
{
    if (!chosen || !Finite3(angle,previous,lo) || !isfinite(hi) || lo > hi) return false;
    float first = ceilf((lo-angle)/360), last = floorf((hi-angle)/360);
    if (first > last) return false;
    float k = roundf((previous-angle)/360);
    float out = angle + 360 * fmaxf(first, fminf(k,last));
    if (!(out >= lo && out <= hi)) return false;
    *chosen = out;
    return true;
}

bool Kin_TraySlot(KinPoint c, float radius, float first, float rotation,
                  int order, unsigned slot, KinPoint *location)
{
    if (!location || slot >= 3 || (order != 1 && order != -1) ||
        !Finite3(c.xMm,c.yMm,c.zMm) || !Finite3(radius,first,rotation) || radius <= 0) return false;
    float angle = (first + rotation + order * (float)slot * GEO_TRAY_SLOT_DEG) * RAD;
    KinPoint out = {c.xMm + radius*cosf(angle), c.yMm + radius*sinf(angle), c.zMm};
    if (!Finite3(out.xMm,out.yMm,out.zMm)) return false;
    *location = out;
    return true;
}

bool Kin_TrayRotation(KinPoint center, KinPoint target, float radiusMm, float tolMm,
                      float firstDeg, int order, unsigned slot, float *rotationDeg)
{
    float x = target.xMm - center.xMm, y = target.yMm - center.yMm;
    float r = hypotf(x,y);
    if (!rotationDeg || slot >= 3 || (order != 1 && order != -1) ||
        !Finite3(radiusMm,tolMm,firstDeg) || !(r > 0) || radiusMm <= 0 || tolMm < 0 ||
        !(fabsf(r - radiusMm) <= tolMm)) return false;
    *rotationDeg = remainderf(atan2f(y,x) / RAD - firstDeg -
                              order * (float)slot * GEO_TRAY_SLOT_DEG, 360.0f);
    return true;
}

float Kin_RockerHeight(float trackMm, float rollDeg)
{
    if (!(trackMm > 0) || !isfinite(trackMm) || !isfinite(rollDeg)) return NAN;
    return trackMm * sinf(rollDeg * RAD);
}

bool Kin_JawReference(float outwardDeg, float *spacingMm, float *heightMm)
{
    if (!spacingMm || !heightMm || !isfinite(outwardDeg)) return false;
    float c = cosf(outwardDeg * RAD), s = sinf(outwardDeg * RAD);
    float gap = GEO_JAW_PIVOT_MM + 2*(GEO_JAW_OUT_MM*c - GEO_JAW_UP_MM*s);
    if (gap < 0) return false;
    *spacingMm = gap;
    *heightMm = GEO_JAW_OUT_MM*s + GEO_JAW_UP_MM*c;
    return true;
}

bool Kin_JawAngle(float spacingMm, float referenceDeg, float *outwardDeg)
{
    if (!outwardDeg || !isfinite(spacingMm) || !isfinite(referenceDeg) || spacingMm < 0)
        return false;
    float length = hypotf(GEO_JAW_OUT_MM, GEO_JAW_UP_MM);
    float ratio = (spacingMm - GEO_JAW_PIVOT_MM) / (2*length);
    if (fabsf(ratio) > 1.000001f) return false;
    float alpha = acosf(fmaxf(-1, fminf(1, ratio))) / RAD;
    float bias = atan2f(-GEO_JAW_UP_MM, GEO_JAW_OUT_MM) / RAD - referenceDeg;
    float a = remainderf(bias + alpha,360), b = remainderf(bias - alpha,360);
    *outwardDeg = referenceDeg + (fabsf(a) < fabsf(b) ? a : b);
    return true;
}
