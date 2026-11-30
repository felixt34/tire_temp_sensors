# Porting plan: STM32F446RE (Nucleo) → STM32G431KBT (custom PCB)

Branch: `custom-pcb`
Source project: `IR_TEMP_SENSOR/` (F446RE, working on dev board)
Target project: `IR_TEMP_SENSOR_3/` (G431KBTx, LQFP32; currently `.ioc` only)

## 1. What changes between the two chips

| Area | F446RE (today) | G431KB (custom PCB) | Impact |
|---|---|---|---|
| Flash / RAM | 512 KB / 128 KB | **128 KB / 32 KB** | Flash fine (~50 KB Debug build). RAM fine overall, but **the stack is too small** (see §3) |
| MLX I2C | FMPI2C1 (PC6/PC7), `hfmpi2c1`, `HAL_FMPI2C_*` | **I2C3** (SCL=PA8, SDA=PB5), `hi2c3`, `HAL_I2C_*` | Rewrite `mlx_platform_stm32_hal.c` I2C calls |
| CAN | bxCAN `CAN1`, `hcan1`, `HAL_CAN_*`, ESR register | **FDCAN1** in classic mode (RX=PA11, TX=PA12), `hfdcan1`, `HAL_FDCAN_*`, PSR/ECR registers | Rewrite `can_hw.c` (filter, TX, RX, bitrate switch, diagnostics) |
| Settings flash | Sector 7 @ 0x08060000 (128 KB sector), 32-bit word program | **Last 2 KB page @ 0x0801F800** (page 63), **64-bit double-word program only** | Rewrite `flash_settings.c` storage backend; keep the same API and record format |
| Debug UART | USART2 → ST-LINK VCP (`MLX_Print`, UART command console in `can_app.c`) | **No UART in the .ioc** | Decision needed (§4) |
| Board support | Nucleo BSP (LED2, user button) | None | Remove `BSP_*` calls and `stm32f4xx_nucleo.h` |
| Clock | HSI → PLL, 84 MHz SYSCLK, APB1 42 MHz | Currently **HSI 16 MHz, no PLL** | Set up the PLL (§2) |

Hardware-independent files can be copied as-is: `MLX90640_API.c/.h`, `mlx_app.c/.h`, `mlx_strip_calc.c/.h`, `tire_track.c/.h`, and most of `can_app.c/.h` (only its HAL include and the UART console part change).

## 2. CubeMX changes needed in `IR_TEMP_SENSOR_3.ioc` (do these in the GUI)

1. **Project Manager → Toolchain/IDE: STM32CubeIDE.** It's currently set to **EWARM V8.50**, which generates an IAR project.
2. **Project Manager → Linker settings: Minimum Stack Size `0x1000`** (4 KB), Heap `0x200`. It's 0x400 now (see §3).
3. **Clock:** HSI 16 MHz → PLL (M=4, N=85, R=2) → **SYSCLK 170 MHz**, AHB/APB1/APB2 /1. Set **FDCAN clock source = PCLK1 (170 MHz)** and **I2C3 clock source = HSI (16 MHz)** so the I2C timing doesn't depend on the CPU clock.
4. **FDCAN1:** Frame format Classic, Mode Normal, **Nominal prescaler 20, Sync seg 1, Time seg1 13, Time seg2 3** → 170 MHz / (20·17) = **500 kbit/s exactly**, sample point 82 %. Auto retransmission **Disable** (matches the F446 setup). Std filters ≥ 1. **Tx FIFO queue elements 3.**
5. **I2C3:** Fast Mode Plus 1 MHz, analog filter on, Fast-Mode-Plus drive on PA8/PB5. CubeMX recalculates `Timing` when the clock source is HSI.
6. **Debug UART:** see §4.
7. Generate code, open it in STM32CubeIDE, check it builds empty, then commit and push to `custom-pcb`.

## 3. RAM budget (32 KB)

From the F446 build map: `.data`+`.bss` ≈ 7.7 KB (the `paramsMLX90640` struct accounts for most of it). Large **stack** locals:
- `eeData[832]` in `MLX_App_Init` → 1.7 KB
- `frameData[834]` in the frame read → 1.7 KB
- the 2 KB static I2C buffer in `mlx_platform` is in `.bss`, already counted

CubeMX's default 1 KB stack would overflow on the first EEPROM dump. 4 KB stack + 7.7 KB static leaves ~20 KB free. I'll also cut the I2C bounce buffer to the 1668 bytes actually needed, and can convert in place to drop it entirely if RAM gets tight.

## 4. Open decisions

- **Debug output / UART console.** `MLX_Print` and the `CAN_DEBUG_UART_COMMANDS` console both use USART2. Options:
  a. Add **USART2 on PA2 (TX) / PA3 (RX)**, which are free on the pinout, *if* they're routed to a header or test pads on the PCB.
  b. **SWO/ITM on PB3.** Output only, through the ST-LINK. No console input.
  c. Compile prints out (`MLX_Print` = no-op) and keep CAN as the only interface.
- **CAN transceiver standby pin** (TJA1051T-3 `S`): assumed tied to GND on the PCB. If it's on a GPIO, it needs a pin set low at boot.
- **Status LED:** none in the .ioc. Add one if the PCB has it.
- **Default bitrate:** keep 500 kbit/s (F446 default)? The G431 .ioc currently computes 333 kbit/s.

## 5. Code porting steps (after CubeMX generation)

1. **Copy portable sources** from `IR_TEMP_SENSOR/Core` into `IR_TEMP_SENSOR_3/Core` (Inc + Src), and change `stm32f4xx_hal.h` → `main.h` (or `stm32g4xx_hal.h`) everywhere.
2. **`mlx_platform_stm32_hal.c`:** `FMPI2C_HandleTypeDef hfmpi2c1` → `I2C_HandleTypeDef hi2c3`; `HAL_FMPI2C_Mem_Read/Write/Master_Transmit` → `HAL_I2C_*`; `FMPI2C_MEMADD_SIZE_16BIT` → `I2C_MEMADD_SIZE_16BIT`; UART backend per §4.
3. **`can_hw.c` → FDCAN:**
   - Init: `HAL_FDCAN_ConfigGlobalFilter(accept non-matching std → RX FIFO0, reject remote)`, then `HAL_FDCAN_Start`.
   - Send: `FDCAN_TxHeaderTypeDef` (`IdType=FDCAN_STANDARD_ID`, `TxFrameType=FDCAN_DATA_FRAME`, `DataLength=FDCAN_DLC_BYTES_n`, `FDFormat=FDCAN_CLASSIC_CAN`, `BitRateSwitch=OFF`), wait on `HAL_FDCAN_GetTxFifoFreeLevel` (3 slots, same 10 ms timeout logic), then `HAL_FDCAN_AddMessageToTxFifoQ`.
   - Poll: `HAL_FDCAN_GetRxFifoFillLevel` / `HAL_FDCAN_GetRxMessage(FDCAN_RX_FIFO0)`, and convert the DLC code back to a byte count.
   - Bitrate switch at 170 MHz with 17 TQ/bit: 1 M → presc 10, 500 k → 20, 250 k → 40, 100 k → 100 (all exact). `HAL_FDCAN_Stop` → set `Init.NominalPrescaler/TimeSeg1/TimeSeg2` → `HAL_FDCAN_Init` → re-filter → `HAL_FDCAN_Start`.
   - Diagnostics: rewrite `printCanDiagnosticsIfBad()` using `HAL_FDCAN_GetProtocolStatus` (BusOff, ErrorPassive, Warning, LastErrorCode) and `HAL_FDCAN_GetErrorCounters` (TEC/REC). Same messages as today.
4. **`flash_settings.c`:** page 63 @ `0x0801F800`, `FLASH_TYPEERASE_PAGES` / `Banks=FLASH_BANK_1` / `Page=63`, program with `FLASH_TYPEPROGRAM_DOUBLEWORD`. Pack the 7-word record as 4 double-words. Clear `FLASH->SR` error flags before erasing. Keep the "CAN2" magic and the validation logic. Reserve the page in the linker script (`FLASH LENGTH = 126K`) so code can never grow into it.
5. **`main.c`:** add `MLX_App_Init()`, `CAN_App_Init()` and the 3-call main loop in the USER CODE sections. Drop the `BSP_LED_Init` / `BSP_PB_Init` calls.
6. **`can_app.c`:** swap the HAL include. Update the UART console to the §4 choice (or `#define CAN_DEBUG_UART_COMMANDS 0`).
7. Update comments that mention F446/FMPI2C/bxCAN/Sector 7.

## 6. Verification

- **Here (before you flash):** I'll compile the ported project in the cloud with `arm-none-eabi-gcc` and the STM32CubeG4 HAL to catch API/typing mistakes and to check the `.bss`/stack fit in 32 KB.
- **On the PCB (you):**
  1. SWD connects and the clock runs (toggle a pin or check the debugger).
  2. The MLX90640 ACKs at 0x33, the EEPROM dump/param extraction succeeds, and temperatures look sane.
  3. CAN frames 0x100–0x103 show up on the sniffer at 500 kbit/s, with no BOFF/LEC=3 diagnostics.
  4. A config message over CAN gets stored, survives a power cycle, and the deferred bitrate change applies on the next boot.
  5. The frame rate matches the F446 (the G431 at 170 MHz with an FPU should be ≥ the F446 at 84 MHz).

## 7. Order of work

1. ✅ Create branch `custom-pcb`, commit this plan
2. ⏳ You: make the CubeMX changes from §2, generate code, push
3. Me: port the code (§5), build-check (§6), push — ✅ done for the application layer in `IR_TEMP_SENSOR_3/Core` (compiles warning-free against the G4 HAL; see `IR_TEMP_SENSOR_3/Core/README_PORT.md`). Still open: merge into the generated project once step 2 is done, and the §4 UART decision (default for now: no console, optional RAM log)
4. You: pull, build in CubeIDE, flash the PCB, report back
5. Bring-up fixes
