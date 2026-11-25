Import("env")

import shutil
from pathlib import Path

STEPPER_DRIVERS = [
    "SimpleFOCDrivers/src/motors/HybridStepperMotorOld",
    "SimpleFOCDrivers/src/motors/HybridStepperMotor",
]

NOTE = "targets the SimpleFOC 2.2 'int init()' API and cannot compile against 2.3.3"


def prune():
    libdeps = Path(env.subst("$PROJECT_LIBDEPS_DIR")) / env.subst("$PIOENV")
    for relative in STEPPER_DRIVERS:
        target = libdeps / relative
        if target.is_dir():
            shutil.rmtree(target, ignore_errors=True)
            print("[easypicker] pruned %s: %s" % (relative, NOTE))


prune()
env.AddPreAction("$BUILD_DIR/${PROGNAME}.elf", lambda target, source, env: prune())
