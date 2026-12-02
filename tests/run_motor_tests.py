"""Host tests for every motor/ID/key polarity. Optional full ARM build matrix."""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def run(command, *, expected_success=True, quiet=False):
    result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, errors="replace")
    if (result.returncode == 0) != expected_success:
        raise RuntimeError(f"Command: {command}\n{result.stdout}\n{result.stderr}")
    if not quiet and result.stdout:
        print(result.stdout.strip(), flush=True)
    return result


def host_tests():
    common = [
        "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-Itests/stubs", "-Iapplication", "-Imodules/motor/DMmotor",
    ]
    with tempfile.TemporaryDirectory(prefix="mc02-motor-tests-") as temp:
        exe = str(Path(temp) / "motor_test.exe")
        for motor, ids in [(1, (1, 4, 5, 8)), (2, (1, 4, 5, 7)), (3, (1, 15)), (4, (1, 15)),
                           (5, (1, 4, 5, 8))]:
            for motor_id in ids:
                for key_level in (0, 1):
                    defines = [f"-DMOTOR_TEST_MOTOR={motor}", f"-DMOTOR_TEST_MOTOR_ID={motor_id}",
                               f"-DMOTOR_TEST_KEY_ACTIVE_LEVEL={key_level}"]
                    run(common + defines + ["tests/test_motor_test.c", "application/motor_test.c",
                                            "modules/motor/DMmotor/dmmotor.c", "-lm", "-o", exe])
                    run([exe])
        for motor, motor_id in [(0, 1), (6, 1), (1, 0), (1, 9), (2, 8), (3, 0), (4, 16), (5, 9)]:
            run(common + [f"-DMOTOR_TEST_MOTOR={motor}", f"-DMOTOR_TEST_MOTOR_ID={motor_id}",
                          "-fsyntax-only", "application/motor_test.c"],
                expected_success=False, quiet=True)
        # Also exercise the optimized implementation used by release builds.
        for motor in range(1, 6):
            run(common + ["-O2", f"-DMOTOR_TEST_MOTOR={motor}", "tests/test_motor_test.c",
                          "application/motor_test.c", "modules/motor/DMmotor/dmmotor.c", "-lm", "-o", exe])
            run([exe])
        # Verify fire-rate and bullets-per-rev overrides for geared motors (M3508/M2006).
        for motor in (1, 5):
            run(common + [f"-DMOTOR_TEST_MOTOR={motor}", "-DMOTOR_TEST_FIRE_RATE_HZ=20.0f",
                          "-DMOTOR_TEST_BULLETS_PER_REV=8.0f", "tests/test_motor_test.c",
                          "application/motor_test.c", "modules/motor/DMmotor/dmmotor.c", "-lm", "-o", exe])
            run([exe])
    task = (ROOT / "application/robot.c").read_text(encoding="utf-8")
    assert task.count("osThreadDef(") == 1
    assert "vTaskDelayUntil" in task
    can = (ROOT / "bsp/can/bsp_can.c").read_text(encoding="utf-8")
    registration = can.split("CANInstance *CANRegister(", 1)[1]
    assert registration.index("CANAddFilter(instance)") < registration.index("CANServiceInit()")
    print("PASS: 30 host configurations, 5 optimized builds, 8 invalid configurations, task/CAN isolation", flush=True)


def firmware_tests():
    try:
        # End on the header-selected default, so the debugger still uses the header choice.
        for motor in (1, 2, 3, 4, 5, ""):
            print(f"Building ARM firmware: motor={motor or 'header default'}", flush=True)
            run(["cmake", "--preset", "Debug", f"-DMOTOR_TEST_MOTOR={motor}"], quiet=True)
            result = run(["cmake", "--build", "--preset", "Debug", "--parallel", "4"], quiet=True)
            warnings = [line for line in (result.stdout + result.stderr).splitlines() if "warning:" in line]
            print(f"PASS ARM motor={motor or 'header default'}; compiler warnings={len(warnings)}", flush=True)
            for line in warnings:
                print(line, flush=True)
    finally:
        run(["cmake", "--preset", "Debug", "-DMOTOR_TEST_MOTOR="], quiet=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--firmware", action="store_true", help="also build all five STM32 configurations")
    args = parser.parse_args()
    host_tests()
    if args.firmware:
        firmware_tests()
