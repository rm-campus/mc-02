"""Exercise individual and combined robot motion paths with the UART7 fixture."""
import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile
from run_servo_tests import UART, CMSIS

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument("--cc", default=shutil.which("gcc") or r"E:\CLion\CLion 2026.2.2\bin\mingw\bin\gcc.exe")
args = parser.parse_args()
sources = ["tests/robot_motion_test.c", "App/Src/robot_control.c", "App/Src/robot_servo.c",
           "App/Src/motor_debug.c", "App/Src/mecanum.c", "App/Src/servo_app.c",
           "Bsp/Src/servo_uart.c", "Bsp/Src/zp_servo.c", "Bsp/Src/fs_servo.c", "App/Src/usb_app.c",
           "App/Src/servo_usb.c", "App/Src/robot_servo_usb.c", "App/Src/flash_tasks.c", "App/Src/motor_debug_usb.c"]
with tempfile.TemporaryDirectory() as d:
    directory = Path(d)
    for name, data in {"usart.h": UART, "cmsis_os2.h": CMSIS, "main.h": '#include "usart.h"\n',
                       "FreeRTOS.h": "#pragma once\n",
                       "task.h": "void test_enter(void);\nvoid test_exit(void);\n#define taskENTER_CRITICAL() test_enter()\n#define taskEXIT_CRITICAL() test_exit()\n"}.items():
        (directory/name).write_text(data, encoding="utf-8")
    telemetry = ["-DROBOT_SERVO_TELEMETRY_ENABLE=1"]
    base = [args.cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
            "-DROBOT_CONTROL_ENABLE=1", "-I", str(directory), "-I", "App/Inc", "-I", "Bsp/Inc"]
    for profile in ([], ["-DROBOT_TRACK_M=0.30f", "-DROBOT_WHEELBASE_M=0.40f"], telemetry):
        exe = directory/"motion.exe"
        subprocess.run([*base, *profile, *sources, "-lm", "-o", str(exe)], check=True, cwd=root, timeout=30)
        subprocess.run([str(exe)], check=True, timeout=20)
        if profile == telemetry:
            subprocess.run([str(exe), "usb_waveform"], check=True, timeout=20)
    gear_exe = directory/"gear.exe"
    gear_sources = ["tests/robot_servo_gear_test.c", *sources[1:], "-Wl,--wrap=Zp_Build",
                    "-Wl,--wrap=ServoUart_Read", "-Wl,--wrap=Servo_RcMovePulse", "-lm", "-o", str(gear_exe)]
    subprocess.run([*base, *gear_sources], check=True, cwd=root, timeout=30)
    uart_fault_cases = ("uart_fault_window", "uart_rearm_retry", "uart_gear_cut", "uart_tc_pending",
                        "uart_rx_pending", "uart_init_wrap", "uart_no_reply", "uart_valid_nul",
                        "uart_fault_after_timeout")
    for case in ("move_cadence", "move_during_query", "move_generations", "local_rejection", "position_age",
                 "metadata_fairness", "axis_failures", "rx_noise", "scope", "grip", "tc", "reply",
                 "before_send", "usb", "usb_backpressure", *uart_fault_cases):
        subprocess.run([str(gear_exe), case], check=True, timeout=20)
    subprocess.run([*base, "-DSERVO_RX_TRACE_ENABLE=0", *gear_sources], check=True, cwd=root, timeout=30)
    for case in ("usb_off", "rx_noise", *uart_fault_cases):
        subprocess.run([str(gear_exe), case], check=True, timeout=20)
    subprocess.run([*base, *telemetry, "-DSERVO_FASHIONSTAR_GRIPPER=1", *sources, "-lm", "-o", str(exe)],
                   check=True, cwd=root, timeout=30)
    subprocess.run([str(exe), "fashionstar"], check=True, timeout=20)
    subprocess.run([str(exe), "usb_waveform"], check=True, timeout=20)
