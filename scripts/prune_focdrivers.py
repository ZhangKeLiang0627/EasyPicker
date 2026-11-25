Import("env")

import shutil
from pathlib import Path

INCOMPATIBLE = [
    "SimpleFOCDrivers/src/motors/HybridStepperMotorOld",
]


def prune():
    libdeps = Path(env.subst("$PROJECT_LIBDEPS_DIR")) / env.subst("$PIOENV")
    for relative in INCOMPATIBLE:
        target = libdeps / relative
        if target.is_dir():
            shutil.rmtree(target, ignore_errors=True)
            print("prune: removed %s (targets SimpleFOC 2.2 API, breaks on 2.3.3)" % relative)


prune()
env.AddPreAction("$BUILD_DIR/${PROGNAME}.elf", lambda target, source, env: prune())
