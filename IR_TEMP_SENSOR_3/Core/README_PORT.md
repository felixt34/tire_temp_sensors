# G431 application sources (custom PCB)

These files are the application layer ported from the Nucleo-F446 project (`../../IR_TEMP_SENSOR`).
They compile warning-free with `arm-none-eabi-gcc` against ST's STM32G4 HAL headers. They have
**not** been linked or run on hardware yet.

## Status (after the CubeMX project was pushed)

The application files now sit in the same `Core/` as the generated code, so they are part of the
CubeIDE project already. `main.c` has the `MLX_App_Init / CAN_App_Init` calls and the three loop
calls in its USER CODE blocks, and the linker `FLASH` length is 126K (page 63 reserved; CubeMX may
overwrite the `.ld` when you regenerate: re-apply it, the image is only ~31 KB so there is no real
collision risk). Full firmware (generated code + these sources + ST HAL) links with the project's
own linker script: 30.9 KB flash, about 6.9 KB static RAM plus the 4.6 KB heap+stack reservation.
Steps 1-3 below are therefore done; they are kept for reference.

## Using them with the CubeMX-generated project

1. Apply the CubeMX changes listed in `../../PORTING_PLAN_G431.md` section 2 (toolchain =
   STM32CubeIDE, 170 MHz clock, FDCAN classic 500 kbit/s, I2C3 Fast Mode Plus) and generate the code
   into `IR_TEMP_SENSOR_3/`.
2. Merge `Core/Inc` and `Core/Src` from this folder into the generated `Core/` (the generated
   `main.c`, `main.h`, `stm32g4xx_*.c` are yours; nothing here replaces them). Handles used:
   `hi2c3`, `hfdcan1` (and `huart2` only if you enable the UART options below).
3. In `main.c` USER CODE blocks:
   ```c
   /* USER CODE BEGIN Includes */
   #include "mlx_app.h"
   #include "can_app.h"
   /* USER CODE END Includes */
   ...
   /* USER CODE BEGIN 2 */
   MLX_App_Init();
   CAN_App_Init();
   /* USER CODE END 2 */
   ...
   /* USER CODE BEGIN 3 */   /* inside while(1) */
   MLX_App_Loop();
   CAN_App_SendPixelStrip(MLX_App_GetStripResult());
   CAN_App_PollCommands();
   /* USER CODE END 3 */
   ```
4. Linker script: set `FLASH` length to **126K** so the program can never reach the settings page
   (page 63, 0x0801F800). `flash_settings.c` has a compile-time check on that address.
5. Optional build defines: `MLX_LOG_BACKEND` (0 = no console, default; 1 = RAM ring buffer
   `mlx_log_buf` readable in the debugger; 2 = UART `huart2`) and `CAN_DEBUG_UART_COMMANDS=1`
   (needs `huart2`).

## What changed vs the F446 files

| File | Change |
|---|---|
| `mlx_platform_stm32_hal.c` | `HAL_FMPI2C_*` -> `HAL_I2C_*` on `hi2c3`; UART replaced by `MLX_LOG_BACKEND`; I2C bounce buffer 2048 -> 1672 B |
| `can_hw.c/.h` | bxCAN -> FDCAN1 (classic). Bit timing computed from the FDCAN kernel clock (exact for 1M/500k/250k/100k). Added bus-off restart |
| `flash_settings.c/.h` | Sector 7 word program -> page 63, 64-bit double-word program, magic written last, legacy `CAN1` record dropped |
| `can_app.c/.h` | HAL include; `CAN_DEBUG_UART_COMMANDS` now defaults to 0 (no UART on the PCB) |
| everything else | byte-for-byte the same as the F446 project |

## Build check results (arm-none-eabi-gcc 13.2, -Os, Cortex-M4F, hard float)

Application objects: about 13 KB code, about 6.6 KB static RAM (of 32 KB), plus the 4 KB stack
reserved in CubeMX. Verified configurations: `MLX_LOG_BACKEND` 0 and 1, `CAN_SIMULATE` 0 and 1.

## Not verified (needs the board)

Everything that runs: I2C timing at 1 MHz on PA8/PB5, FDCAN on the real bus, flash erase/program,
the bus-off restart, and the NMI behaviour if power is lost mid-write (see `flash_settings.h`).
