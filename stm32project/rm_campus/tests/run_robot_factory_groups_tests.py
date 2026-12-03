"""Exercise the factory group profile with SBUS DMA and UART7 HAL fixtures."""

import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile


UART = r'''
#pragma once
#include <stdint.h>
typedef struct { uint32_t CR1, CR3, ISR, TDR, RDR; } USART_TypeDef;
typedef struct { USART_TypeDef *Instance; } UART_HandleTypeDef;
typedef struct { uint32_t CCR; } SCB_Type;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
extern UART_HandleTypeDef huart5, huart7;
extern SCB_Type *SCB;

#define SCB_CCR_DC_Msk (1U << 16)
#define UART7_IRQn 82
#define USART_CR1_UE (1U << 0)
#define USART_CR1_RE (1U << 2)
#define USART_CR1_TE (1U << 3)
#define USART_CR1_RXNEIE_RXFNEIE (1U << 5)
#define USART_CR1_TCIE (1U << 6)
#define USART_CR3_EIE (1U << 0)
#define USART_ISR_PE (1U << 0)
#define USART_ISR_FE (1U << 1)
#define USART_ISR_NE (1U << 2)
#define USART_ISR_ORE (1U << 3)
#define USART_ISR_RXNE_RXFNE (1U << 5)
#define USART_ISR_TC (1U << 6)
#define USART_ISR_TXE_TXFNF (1U << 7)
#define USART_ISR_TEACK (1U << 21)
#define UART_FLAG_TC USART_ISR_TC
#define UART_FLAG_TXE USART_ISR_TXE_TXFNF
#define UART_FLAG_TEACK USART_ISR_TEACK
#define UART_CLEAR_TCF USART_ISR_TC
#define UART_CLEAR_PEF USART_ISR_PE
#define UART_CLEAR_FEF USART_ISR_FE
#define UART_CLEAR_NEF USART_ISR_NE
#define UART_CLEAR_OREF USART_ISR_ORE
#define UART_RXDATA_FLUSH_REQUEST (1U << 3)
#define UART_TXDATA_FLUSH_REQUEST (1U << 4)
#define CLEAR_BIT(reg, bits) fixture_uart_clear_bit(&(reg), (bits))
#define SET_BIT(reg, bits) ((reg) |= (bits))
#define MODIFY_REG(reg, clear, set) ((reg) = (((reg) & ~(uint32_t)(clear)) | (set)))
#define READ_REG(reg) fixture_uart_read(&(reg))
#define WRITE_REG(reg, value) fixture_uart_write(&(reg), (value))
#define __HAL_UART_GET_FLAG(h, f) fixture_uart_flag((h), (f))
#define __HAL_UART_CLEAR_FLAG(h, f) fixture_uart_clear((h), (f))
#define __HAL_UART_SEND_REQ(h, r) fixture_uart_request((h), (r))
#define __DMB() ((void)0)

void fixture_uart_clear_bit(uint32_t *reg, uint32_t bits);
uint32_t fixture_uart_read(uint32_t *reg);
void fixture_uart_write(uint32_t *reg, uint32_t value);
uint32_t fixture_uart_flag(UART_HandleTypeDef *uart, uint32_t flag);
void fixture_uart_clear(UART_HandleTypeDef *uart, uint32_t flag);
void fixture_uart_request(UART_HandleTypeDef *uart, uint32_t request);
void HAL_NVIC_ClearPendingIRQ(int irq);
void HAL_NVIC_DisableIRQ(int irq);
void HAL_NVIC_EnableIRQ(int irq);
HAL_StatusTypeDef HAL_HalfDuplex_EnableReceiver(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_HalfDuplex_EnableTransmitter(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t received);
void SCB_CleanInvalidateDCache_by_Addr(uint32_t *addr, int32_t length);
void SCB_InvalidateDCache_by_Addr(uint32_t *addr, int32_t length);
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);
'''

CMSIS = r'''
#pragma once
#include <stdint.h>
typedef void *osThreadId_t;
osThreadId_t osThreadGetId(void);
uint32_t osThreadFlagsSet(osThreadId_t id, uint32_t flags);
'''

TASK = r'''
#pragma once
void test_enter(void);
void test_exit(void);
#define taskENTER_CRITICAL() test_enter()
#define taskEXIT_CRITICAL() test_exit()
'''

SOURCES = (
    "tests/robot_factory_groups_test.c",
    "App/Src/robot_control.c",
    "App/Src/robot_factory_groups.c",
    "App/Src/robot_group_switch.c",
    "Bsp/Src/fxi6x.c",
    "Bsp/Src/robot_group_uart.c",
    "Bsp/Src/zp_servo.c",
)

CASES = (
    "continuous", "direct_entry", "cadence", "limits", "gripper", "gripper_read_limits",
    "gripper_across_gears", "gripper_notifications", "gripper_prefirst_fault", "switch_success",
    "switch_fallback", "scan_deadline", "all_missing", "fallback_history", "rapid_switch",
    "failsafe", "busy", "preemption",
    "uart_fault", "tx_complete", "fault_switch", "tick_wrap",
)

FILES = {"usart.h": UART, "cmsis_os2.h": CMSIS, "FreeRTOS.h": "#pragma once\n", "task.h": TASK}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--cc", default=shutil.which("gcc") or r"E:\CLion\CLion 2026.2.2\bin\mingw\bin\gcc.exe"
    )
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix="robot-factory-groups-") as temp:
        directory = Path(temp)
        for name, data in FILES.items():
            (directory / name).write_text(data, encoding="utf-8")
        base = [
            args.cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
            "-DROBOT_CONTROL_ENABLE=1", "-DROBOT_FACTORY_GROUPS=1",
            "-I", str(directory), "-I", "App/Inc", "-I", "Bsp/Inc",
        ]
        span180 = ["-DROBOT_GRIPPER_SPAN_DEG=180U",
                   "-DROBOT_GROUP_ARM_SPANS_DEG=180.0f,180.0f,180.0f,180.0f"]
        nominal_grip = ["-DROBOT_GRIPPER_SPAN_DEG=270U", "-DROBOT_GRIPPER_SWITCH_DOWN_DEG=95U"]
        gripper_cases = (
            "continuous", "limits", "gripper", "gripper_read_limits",
            "gripper_across_gears", "gripper_notifications",
        )
        profiles = (
            ("default", [], CASES),
            ("span180", [*span180, "-DROBOT_GRIPPER_SWITCH_DOWN_DEG=90U"], gripper_cases),
            ("positive-grip", [*nominal_grip, "-DROBOT_GRIPPER_SWITCH_DOWN_P_SIGN=1",
                               "-DTEST_EXPECTED_GRIPPER_DOWN_P=2203U"], ("limits",)),
            ("negative-grip", [*nominal_grip, "-DROBOT_GRIPPER_SWITCH_DOWN_P_SIGN=-1",
                               "-DTEST_EXPECTED_GRIPPER_DOWN_P=797U"],
             (*gripper_cases, "uart_fault", "fault_switch")),
            ("short-stroke", ["-DROBOT_GRIPPER_SWITCH_DOWN_DEG=60U"],
             ("limits", "gripper_read_limits")),
            ("zero-stroke", ["-DROBOT_GRIPPER_SWITCH_DOWN_DEG=0U"], ("gripper_same_target",)),
        )
        for name, flags, cases in profiles:
            executable = directory / f"{name}.exe"
            subprocess.run(
                [*base, *flags, *SOURCES, "-lm", "-o", str(executable)],
                cwd=root, check=True, timeout=30,
            )
            for case in cases:
                subprocess.run([str(executable), case], check=True, timeout=20)

        invalid_profiles = (
            ("180-degree servo with 95-degree target", [*span180, "-DROBOT_GRIPPER_SWITCH_DOWN_DEG=95U"],
             "ROBOT_GRIPPER_SWITCH_DOWN_DEG"),
            ("zero pulse direction", ["-DROBOT_GRIPPER_SWITCH_DOWN_P_SIGN=0"],
             "ROBOT_GRIPPER_SWITCH_DOWN_P_SIGN"),
        )
        for name, flags, expected in invalid_profiles:
            result = subprocess.run(
                [*base, *flags, "-fsyntax-only", "App/Src/robot_factory_groups.c"],
                cwd=root, capture_output=True, text=True, timeout=30,
            )
            if result.returncode == 0 or expected not in result.stderr:
                raise RuntimeError(f"Expected {expected} compiler error for {name}\n{result.stderr}")
            print(f"PASS: RobotControlFactoryGroups rejects {name}")


if __name__ == "__main__":
    main()
