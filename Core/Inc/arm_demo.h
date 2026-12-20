#ifndef ARM_DEMO_H
#define ARM_DEMO_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    DEMO_OFF, DEMO_CHECK, HOME_Z, HOME_X, HOME_TRAY, HOME_YAW, HOME_GRIP,
    LIFT_EMPTY, APPROACH_PICK, LOWER_PICK, GRASP, LIFT_LOAD, APPROACH_TRAY,
    LOWER_TRAY, DROP_LOAD, CLEAR_TRAY, NEXT_SLOT, DEMO_READY, DEMO_FULL, DEMO_FAULT
} DemoStage;

typedef struct
{
    DemoStage stage, failedStage;
    unsigned loaded;
    const char *fault;
} DemoView;

void ArmDemo_Init(void);
bool ArmDemo_Active(void);
bool ArmDemo_Moving(void);
const DemoView *ArmDemo_View(void);
void ArmDemo_Poll(bool monitorBusy);
bool ArmDemo_Stop(const char *reason);

#endif
