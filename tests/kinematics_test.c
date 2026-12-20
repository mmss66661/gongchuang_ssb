/* Portable C99. See boards/整车解算.md for build and coordinate conventions. */
#include "kinematics.h"
#include "robot_config.h"
#include "arm_config.h"
#include <stdlib.h>
#include <stdio.h>
#include <math.h>

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "line %d: %s\n",__LINE__,#c); exit(1); } } while (0)
#define NEAR(a,b,e) CHECK(fabs((double)(a)-(double)(b)) <= (e))
static unsigned vectors;

static void round_trip(BodyMotion v)
{
    float wheel[4];
    BodyMotion got;
    CHECK(Kin_WheelTravel(v,wheel));
    CHECK(Kin_BodyMotion(wheel,&got));
    NEAR(got.forwardMm,v.forwardMm,0.001);
    NEAR(got.leftMm,v.leftMm,0.001);
    NEAR(got.yawDeg,v.yawDeg,0.001);
    ++vectors;
}

static void chassis(void)
{
    float wheel[4], gain;
    BodyMotion m;
    CHECK(Kin_WheelTravel((BodyMotion){0,100,0},wheel));
    const int signs[4]={1,-1,-1,1};
    for(unsigned i=0;i<4;i++) NEAR(wheel[i],100*signs[i],0.001);
    CHECK(Kin_WheelTravel((BodyMotion){0,0,90},wheel));
    for(unsigned i=0;i<4;i++) NEAR(wheel[i],(i%2?1:-1)*182.5*GEO_PI/2,0.001);
    NEAR(wheel[1]*Kin_MotorRevPerMm()*3200,3842.105263,0.002);
    CHECK(Kin_WheelRpm((BodyMotion){0,0,30},wheel,&gain));
    NEAR(wheel[1],24.01315789,0.0001);NEAR(gain,1,0);
    CHECK(Kin_WheelRpm((BodyMotion){460,800,65},wheel,&gain));
    CHECK(gain<1 && gain>0);
    float peak=0;
    for(unsigned i=0;i<4;i++) peak=fmaxf(peak,fabsf(wheel[i]));
    NEAR(peak,60,0.001);
    CHECK(Kin_BodyMotion(wheel,&m));
    NEAR(m.forwardMm/m.leftMm,460.0/800,1e-5);
    CHECK(Kin_WheelTravel((BodyMotion){100,100,0},wheel));
    NEAR(wheel[1],0,.001); NEAR(wheel[2],0,.001);
    for(int i=-10;i<=10;i++)for(int j=-10;j<=10;j++)for(int k=-10;k<=10;k++)
        round_trip((BodyMotion){i*121.3f,j*133.1f,k*38.9f});
    int64_t turns[4]={65536,65536,65536,65536};
    CHECK(Kin_FromCounts(turns,65536,&m));NEAR(m.forwardMm,76*GEO_PI,.001);
    CHECK(!Kin_FromCounts(turns,0,&m));
    CHECK(!Kin_WheelTravel((BodyMotion){NAN,0,0},wheel));
    BodyMotion world={0,0,0};
    CHECK(Kin_Integrate(&world,(BodyMotion){100*GEO_PI/2,0,90}));
    NEAR(world.forwardMm,100,.001);NEAR(world.leftMm,100,.001);
    CHECK(Kin_Integrate(&world,(BodyMotion){100,0,0}));NEAR(world.leftMm,200,.001);
    NEAR(Kin_RockerHeight(160,0),0,0); NEAR(Kin_RockerHeight(160,30),80,.0001);
}

static void arm(void)
{
    KinPoint p, q, local={14,-62,124};
    BodyMotion frame={-6.5,-50,74};
    CHECK(Kin_ToParent(frame,local,&p)); CHECK(Kin_ToLocal(frame,p,&q));
    NEAR(q.xMm,local.xMm,0.001); NEAR(q.yMm,local.yMm,0.001); NEAR(q.zMm,local.zMm,0);
    float chosen;
    CHECK(Kin_AngleBranch(123.4f,-180,-360,0,&chosen)); NEAR(chosen,-236.6,0.0001);
    CHECK(Kin_AngleBranch(-180,100,-180,180,&chosen)); NEAR(chosen,180,0.0001);
    CHECK(!Kin_AngleBranch(95,0,-45,45,&chosen));
    CHECK(!Kin_AngleBranch(95,NAN,-45,45,&chosen));
    for(int s=-1;s<=1;s++)for(int a=-720;a<=720;a+=2)for(int i=1;i<=12;i++){
        KinJoints in={i*25.1f,i*9.3f,a}, out;
        float side=s*GEO_TIP_SIDE_MM;
        CHECK(Kin_ArmForward(in,side,19,&p));
        CHECK(Kin_ArmInverse(p,side,19,&out));
        NEAR(out.extensionMm,in.extensionMm,.001);NEAR(out.heightMm,in.heightMm,.001);
        NEAR(remainderf(out.yawDeg-in.yawDeg,360),0,.001);
        ++vectors;
    }
    KinJoints out;
    CHECK(!Kin_ArmInverse((KinPoint){5,1,15},GEO_TIP_SIDE_MM,0,&out));
    CHECK(!Kin_ArmInverse((KinPoint){100,NAN,15},GEO_TIP_SIDE_MM,0,&out));
    CHECK(Kin_ArmInverse((KinPoint){310,-70,90},GEO_TIP_SIDE_MM,12,&out));
    CHECK(Kin_ArmForward(out,GEO_TIP_SIDE_MM,12,&q));
    NEAR(q.xMm,310,.001);NEAR(q.yMm,-70,.001);NEAR(q.zMm,90,.001);
    KinScale f;
    CHECK(Kin_FitScale(900,12.5,900+65536,92.5,65536,&f));
    NEAR(f.mmPerRev,80,.001);NEAR(Kin_AxisMm(f,900,65536),12.5,.001);
    NEAR(Kin_AxisCounts(f,92.5,65536),66436,.01);
    CHECK(Kin_FitScale(0,100,-65536,100-GEO_X_MM_PER_REV,65536,&f));
    NEAR(f.mmPerRev,-122.522113,.0001);
    CHECK(!Kin_FitScale(23,15,23,90,65536,&f));
    CHECK(!Kin_FitScale(23,15,53,NAN,65536,&f));
    CHECK(Kin_PhaseDelta(64000,6577,0)==-57423);
    CHECK(Kin_PhaseDelta(64000,6577,1)==8113);
    CHECK(Kin_PhaseDelta(200,65500,-1)==-236);
    NEAR(Kin_AxisMm((KinScale){GEO_Z_MM_PER_REV,0},65536,65536),80,0);
}

static void tooling(void)
{
    float h,w,a;
    CHECK(Kin_JawReference(0,&w,&h));NEAR(w,97.02432,.0001);NEAR(h,-51.08550,.0001);
    for(int i=-40;i<=55;i++)
        if(Kin_JawReference(i,&w,&h)){
            CHECK(Kin_JawAngle(w,i,&a));NEAR(a,i,.01);
        }
    CHECK(!Kin_JawAngle(180,0,&a));
    KinPoint c={GEO_TRAY_F_MM,GEO_TRAY_L_MM,94.32f},p[3];
    for(int sign=-1;sign<=1;sign+=2)for(unsigned i=0;i<3;i++){
        CHECK(Kin_TraySlot(c,GEO_TRAY_RADIUS_MM,81.662f,13,sign,i,&p[i]));
        CHECK(Kin_TrayRotation(c,p[i],GEO_TRAY_RADIUS_MM,.01f,81.662f,sign,i,&a));
        NEAR(a,13,.001);
        NEAR(hypotf(p[i].xMm-c.xMm,p[i].yMm-c.yMm),52,.001);
        if(i>0)NEAR(hypotf(p[i].xMm-p[0].xMm,p[i].yMm-p[0].yMm),90.06664,.001);
    }
    CHECK(!Kin_TraySlot(c,52,0,0,1,3,&p[0]));
    CHECK(!Kin_TrayRotation(c,(KinPoint){0,0,0},52,0,0,1,1,&a));
}
int main(void)
{
    chassis();arm();tooling();
    printf("PASS: %u chassis/arm round trips, encoders, odometry, roller axle, tray and jaw\n",vectors);
    return 0;
}
