/************************************************************************************
* @file     : stm32g431cb.ld
* @brief    : Linker script for the app on STM32G431CB.
* @details  : FLASH 128 KB at 0x08000000 (no bootloader yet).
*             RAM 22 KB at 0x20000000 = SRAM1 16 KB + SRAM2 6 KB: data and stack.
*             CCM SRAM 10 KB: the first 6 KB hold the control interrupt code, run at
*             0x10000000 without flash wait states. The last 4 KB hold a buffer the
*             interrupt never touches, at the alias 0x20005800 + 6 KB.
*             No heap: dynamic memory is forbidden by the project rules.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/

ENTRY(Reset_Handler)

/* Main stack size in byte, checked against free RAM at link time */
_Min_Stack_Size = 0x800;
_Min_Heap_Size = 0x0;

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
    RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 22K
    CCMCODE (rx) : ORIGIN = 0x10000000, LENGTH = 6K
    CCMDATA (rw) : ORIGIN = 0x20007000, LENGTH = 4K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .isr_vector : {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } >FLASH

    /* Every function the control interrupt runs on a normal RUN beat, plus the trip
       path. Must stay before .text: the first match wins. A renamed function falls
       back to flash without an error, so update this list with the code.
       bspCcmInit() copies the section. */
    .ccmtext : {
        . = ALIGN(4);
        _sccmtext = .;
        *(.text.ADC1_2_IRQHandler .text.ADC1_2_IRQHandler.*)
        *(.text.motorCtrlAdcHandler .text.motorCtrlAdcHandler.*)
        *(.text.motorCtrlConvert .text.motorCtrlConvert.*)
        *(.text.motorCtrlStep .text.motorCtrlStep.*)
        *(.text.motorCtrlGoesOn .text.motorCtrlGoesOn.*)
        *(.text.motorCtrlEnter .text.motorCtrlEnter.*)
        *(.text.motorCtrlTrip .text.motorCtrlTrip.*)
        *(.text.motorAngleEstimate .text.motorAngleEstimate.*)
        *(.text.motorFocMeasure .text.motorFocMeasure.*)
        *(.text.motorFocRegulate .text.motorFocRegulate.*)
        *(.text.motorFocApply .text.motorFocApply.*)
        *(.text.motorFocSetFrame .text.motorFocSetFrame.*)
        *(.text.motorModeRun .text.motorModeRun.*)
        *(.text.motorModeEndBeat .text.motorModeEndBeat.*)
        *(.text.motorModeSpin .text.motorModeSpin.*)
        *(.text.motorModeSpinAdvance .text.motorModeSpinAdvance.*)
        *(.text.motorModeCurrentSpin .text.motorModeCurrentSpin.*)
        *(.text.motorModeCurrentStep .text.motorModeCurrentStep.*)
        *(.text.motorModeTorque .text.motorModeTorque.*)
        *(.text.motorServoRun .text.motorServoRun.*)
        *(.text.motorServoSpeedLoop .text.motorServoSpeedLoop.*)
        *(.text.motorServoMeasure .text.motorServoMeasure.*)
        *(.text.motorProtectLimits .text.motorProtectLimits.*)
        *(.text.motorProtectQualify .text.motorProtectQualify.*)
        *(.text.motorScopeSample .text.motorScopeSample.*)
        *(.text.motorScopeStream .text.motorScopeStream.*)
        *(.text.motorTimingRecord .text.motorTimingRecord.*)
        *(.text.motorTimingRecordWrite .text.motorTimingRecordWrite.*)
        *(.text.bspCordicSinCos .text.bspCordicSinCos.*)
        *(.text.focMathClarke3 .text.focMathClarke3.*)
        *(.text.focMathParkSinCos .text.focMathParkSinCos.*)
        *(.text.focMathInvParkSinCos .text.focMathInvParkSinCos.*)
        *(.text.focMathLeadAngle .text.focMathLeadAngle.*)
        *(.text.focMathSvpwm .text.focMathSvpwm.*)
        *(.text.focMathInvClarkeCalc .text.focMathInvClarkeCalc.*)
        *(.text.focMathClampDuty .text.focMathClampDuty.*)
        *(.text.focPiDqStep .text.focPiDqStep.*)
        *(.text.focPiDqFeedForward .text.focPiDqFeedForward.*)
        *(.text.focPiStep .text.focPiStep.*)
        *(.text.scopeCaptureSample .text.scopeCaptureSample.*)
        *(.text.scopeCaptureIsReady .text.scopeCaptureIsReady.*)
        *(.text.scopeQueuePush .text.scopeQueuePush.*)
        *(.text.as5600GetSample .text.as5600GetSample.*)
        *(.text.bspAdcReadRaw .text.bspAdcReadRaw.*)
        *(.text.bspAdcDebugPinLow .text.bspAdcDebugPinLow.*)
        *(.text.bspAdcDebugPinHigh .text.bspAdcDebugPinHigh.*)
        *(.text.bspPwmSetDuty .text.bspPwmSetDuty.*)
        *(.text.bspPwmDutyToCompare .text.bspPwmDutyToCompare.*)
        *(.text.bspPwmOutputEnable .text.bspPwmOutputEnable.*)
        *(.text.bspPwmOutputDisable .text.bspPwmOutputDisable.*)
        *(.text.bspTickGetCycles .text.bspTickGetCycles.*)
        *(.text.bspTickGetMs .text.bspTickGetMs.*)
        . = ALIGN(4);
        _eccmtext = .;
    } >CCMCODE AT> FLASH
    _siccmtext = LOADADDR(.ccmtext);

    .text : {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.glue_7)
        *(.glue_7t)
        *(.eh_frame)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
        _etext = .;
    } >FLASH

    .rodata : {
        . = ALIGN(4);
        *(.rodata)
        *(.rodata*)
        . = ALIGN(4);
    } >FLASH

    .ARM.extab : {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } >FLASH

    .ARM : {
        __exidx_start = .;
        *(.ARM.exidx*)
        __exidx_end = .;
    } >FLASH

    .preinit_array : {
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array*))
        PROVIDE_HIDDEN(__preinit_array_end = .);
    } >FLASH

    .init_array : {
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array*))
        PROVIDE_HIDDEN(__init_array_end = .);
    } >FLASH

    .fini_array : {
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array*))
        PROVIDE_HIDDEN(__fini_array_end = .);
    } >FLASH

    _sidata = LOADADDR(.data);

    .data : {
        . = ALIGN(4);
        _sdata = .;
        *(.data)
        *(.data*)
        *(.RamFunc)
        *(.RamFunc*)
        . = ALIGN(4);
        _edata = .;
    } >RAM AT> FLASH

    /* RTT buffer of the scope: main loop and J-Link only. Cleared by bspCcmInit() */
    .ccmbss (NOLOAD) : {
        . = ALIGN(4);
        _sccmbss = .;
        *(.bss.gPortScopeRttBuffer)
        . = ALIGN(4);
        _eccmbss = .;
    } >CCMDATA

    .bss : {
        . = ALIGN(4);
        _sbss = .;
        __bss_start__ = _sbss;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        __bss_end__ = _ebss;
    } >RAM

    /* Reserve the stack (and the empty heap) so overflowing RAM fails the link */
    ._user_heap_stack : {
        . = ALIGN(8);
        PROVIDE(end = .);
        PROVIDE(_end = .);
        . = . + _Min_Heap_Size;
        . = . + _Min_Stack_Size;
        . = ALIGN(8);
    } >RAM

    /DISCARD/ : {
        libc.a(*)
        libm.a(*)
        libgcc.a(*)
    }

    .ARM.attributes 0 : { *(.ARM.attributes) }
}

/**************************End of file********************************/
