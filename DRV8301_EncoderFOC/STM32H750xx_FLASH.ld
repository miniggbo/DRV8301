/*
******************************************************************************
**

**  File        : LinkerScript.ld
**
**  Author		: STM32CubeMX
**
**  Abstract    : Linker script for STM32H750VBTx series
**                128Kbytes FLASH and 1056Kbytes RAM
**
**                Set heap size, stack size and stack location according
**                to application requirements.
**
**                Set memory bank area and size if external memory is used.
**
**  Target      : STMicroelectronics STM32
**
**  Distribution: The file is distributed “as is,” without any warranty
**                of any kind.
**
*****************************************************************************
** @attention
**
** <h2><center>&copy; COPYRIGHT(c) 2025 STMicroelectronics</center></h2>
**
** Redistribution and use in source and binary forms, with or without modification,
** are permitted provided that the following conditions are met:
**   1. Redistributions of source code must retain the above copyright notice,
**      this list of conditions and the following disclaimer.
**   2. Redistributions in binary form must reproduce the above copyright notice,
**      this list of conditions and the following disclaimer in the documentation
**      and/or other materials provided with the distribution.
**   3. Neither the name of STMicroelectronics nor the names of its contributors
**      may be used to endorse or promote products derived from this software
**      without specific prior written permission.
**
** THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
** AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
** IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
** DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
** FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
** DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
** SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
** CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
** OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
** OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
**
*****************************************************************************
*/

/* Entry Point */
ENTRY(Reset_Handler)

/* Specify the memory areas */
MEMORY
{
DTCMRAM (xrw)      : ORIGIN = 0x20000000, LENGTH = 128K
RAM (xrw)      : ORIGIN = 0x24000000, LENGTH = 512K
RAM_D2 (xrw)      : ORIGIN = 0x30000000, LENGTH = 288K
RAM_D3 (xrw)      : ORIGIN = 0x38000000, LENGTH = 64K
ITCMRAM (xrw)      : ORIGIN = 0x00000000, LENGTH = 64K
FLASH (rx)      : ORIGIN = 0x8000000, LENGTH = 128K
}

/* Highest address of the user mode stack */
_estack = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);    /* end of RAM */
_sstack = _estack - _Min_Stack_Size;
/* Generate a link error if heap and stack don't fit into RAM */
_Min_Heap_Size = 0x200;      /* required amount of heap  */
_Min_Stack_Size = 0x400; /* required amount of stack */

/* Define output sections */
SECTIONS
{
  /* The startup code goes first into FLASH */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector)) /* Startup code */
    . = ALIGN(4);
  } >FLASH

  /* 数学与正常ADC实时入口驻留ITCM；启动、打印及异常回退仍留Flash。 */
  .itcm 0x00000100 :
  {
    _sitcm = .;
    /* 仅独立关桥数学模块启用LTO，合并后的代码与常量保持驻留ITCM。 */
    *ltrans*.o(.text* .rodata*)
    *foc_math.c.obj(.text* .rodata*)
    *motor_foc_observation.c.obj(.text* .rodata*)
    *motor_current_pi.c.obj(.text* .rodata*)
    *motor_foc_frame_transfer.c.obj(.text* .rodata*)
    *motor_foc_transfer_probe.c.obj(.text* .rodata*)
    *motor_foc_chain_probe.c.obj(.text* .rodata*)
    *motor_foc_same_frame.c.obj(.text* .rodata*)
    *foc_run.c.obj(.text.motor_foc_chain_probe_clock)
    *motor_pwm_plan.c.obj(.text* .rodata*)
    *motor_pwm_execution.c.obj(.text* .rodata*)
    *motor_resistance_probe.c.obj(.text* .rodata*)
    *motor_inductance_capture.c.obj(.text* .rodata*)
    *motor_foc_run_shadow.c.obj(.text* .rodata*)
    *motor_bemf_filter_gain_50hz.c.obj(.text* .rodata*)
    *motor_foc_startup.c.obj(.text* .rodata*)
    *motor_foc_handover.c.obj(.text* .rodata*)
    *motor_bemf_model.c.obj(.text* .rodata*)
    *motor_bemf_track.c.obj(.text* .rodata*)
    *motor_bemf_pll.c.obj(.text* .rodata*)
      *foc_phase_pll_float_experiment.c.obj(.text* .rodata*)
    *motor_bemf_lag.c.obj(.text* .rodata*)
    *motor_bemf_lag_50hz.c.obj(.text* .rodata*)
    *libm.a:libm_a-ef_atan2.o(.text* .rodata*)
    *libm.a:libm_a-sf_atan.o(.text* .rodata*)
    *libm.a:libm_a-ef_fmod.o(.text* .rodata*)
    *libm.a:libm_a-wf_atan2.o(.text* .rodata*)
    *libm.a:libm_a-wf_fmod.o(.text* .rodata*)
    *libm.a:libm_a-wf_remainder.o(.text* .rodata*)
    *libm.a:libm_a-ef_remainder.o(.text* .rodata*)
    *libc_nano.a:libc_a-memcmp.o(.text* .rodata*)
    *foc_run.c.obj(.text.run_safe .text.run_live_safe .text.run_mode .text.run_adc_mode .text.run_peer_off .text.run_submit)
    *foc_run.c.obj(.text.foc_run_observer_irq)
    *foc_run.c.obj(.text.run_inductance_frame)
    *foc_run.c.obj(.text.motor_foc_clear .text.run_observer_record .text.run_observer_speed_trace .text.run_observer_speed_trace_values)
    *foc_bus.c.obj(.text.foc_bus_capture .text.foc_bus_get .text.poll_delivery .text.configuration_valid .text.publish .text.invalidate .text.bus_millivolts)
    *stm32h7xx_it.c.obj(.text.PendSV_Handler)
    *foc_run.c.obj(.text.foc_run_adc_irq .text.foc_run_period_irq .text.foc_run_watchdog_irq .text.foc_run_emergency_off)
    *motor_foc_shadow.c.obj(.text* .rodata*)
    *motor_current_frame.c.obj(.text* .rodata*)
    *stm32h7xx_it.c.obj(.text.ADC_IRQHandler)
    *stm32h7xx_it.c.obj(.text.TIM1_UP_IRQHandler .text.TIM5_IRQHandler)
    *foc_current.c.obj(.text.foc_current_adc_vector_enter .text.foc_current_adc_fast_irq .text.foc_current_adc_irq)
    *foc_current.c.obj(.text.foc_current_outputs_off .text.foc_current_safe)
    *foc_epoch.c.obj(.text.foc_epoch_snapshot)
    *stm32h7xx_hal_adc_ex.c.obj(.text.HAL_ADCEx_InjectedGetValue)
    *libm.a:libm_a-wf_hypot.o(.text* .rodata*)
    *libm.a:libm_a-ef_hypot.o(.text* .rodata*)
    *libm.a:libm_a-sf_finite.o(.text* .rodata*)
    *libm.a:libm_a-ef_sqrt.o(.text* .rodata*)
    *libm.a:libm_a-sinf.o(.text* .rodata*)
    *libm.a:libm_a-cosf.o(.text* .rodata*)
    *libm.a:libm_a-sincosf.o(.text* .rodata*)
    *libm.a:libm_a-sincosf_data.o(.text* .rodata*)
    /* 三角函数约简所需l2d与其他转换共用此汇编段，必须整体保留。 */
    *libgcc.a:_arm_addsubdf3.o(.text* .rodata*)
    . = ALIGN(4);
    _eitcm = .;
  } >ITCMRAM AT>FLASH
  _siitcm = LOADADDR(.itcm);
  ASSERT(_sitcm == ADDR(.itcm) && _eitcm - _sitcm == SIZEOF(.itcm), "ITCM复制边界未覆盖整个节")
  ASSERT(_eitcm <= ORIGIN(ITCMRAM) + LENGTH(ITCMRAM), "ITCM overflow")
  ASSERT((_sitcm & 3) == 0 && (_eitcm & 3) == 0 && (_siitcm & 3) == 0, "ITCM alignment")

  /* The program code and other data goes into FLASH */
  .text :
  {
    . = ALIGN(4);
    *(.text)           /* .text sections (code) */
    *(.text*)          /* .text* sections (code) */
    *(.glue_7)         /* glue arm to thumb code */
    *(.glue_7t)        /* glue thumb to arm code */
    *(.eh_frame)

    KEEP (*(.init))
    KEEP (*(.fini))

    . = ALIGN(4);
    _etext = .;        /* define a global symbols at end of code */
  } >FLASH

  /* Constant data goes into FLASH */
  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)         /* .rodata sections (constants, strings, etc.) */
    *(.rodata*)        /* .rodata* sections (constants, strings, etc.) */
    . = ALIGN(4);
  } >FLASH

  .ARM.extab (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >FLASH

  .ARM (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >FLASH

  .preinit_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .init_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .fini_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
    . = ALIGN(4);
  } >FLASH

  /* used by the startup to initialize data */
  _sidata = LOADADDR(.data);

  /* Initialized data sections goes into RAM, load LMA copy after code */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;        /* create a global symbol at data start */
    *(.data)           /* .data sections */
    *(.data*)          /* .data* sections */
    *(.RamFunc)        /* .RamFunc sections */
    *(.RamFunc*)       /* .RamFunc* sections */

    . = ALIGN(4);
  } >DTCMRAM AT> FLASH

 /* Initialized TLS data section */
  .tdata : ALIGN(4)
  {
    *(.tdata .tdata.* .gnu.linkonce.td.*)
    . = ALIGN(4);
    _edata = .;        /* define a global symbol at data end */
    PROVIDE(__data_end = .);
    PROVIDE(__tdata_end = .);
  } >DTCMRAM AT> FLASH

  PROVIDE( __tdata_start = ADDR(.tdata) );
  PROVIDE( __tdata_size = __tdata_end - __tdata_start );

  PROVIDE( __data_start = ADDR(.data) );
  PROVIDE( __data_size = __data_end - __data_start );

  PROVIDE( __tdata_source = LOADADDR(.tdata) );
  PROVIDE( __tdata_source_end = LOADADDR(.tdata) + SIZEOF(.tdata) );
  PROVIDE( __tdata_source_size = __tdata_source_end - __tdata_source );

  PROVIDE( __data_source = LOADADDR(.data) );
  PROVIDE( __data_source_end = __tdata_source_end );
  PROVIDE( __data_source_size = __data_source_end - __data_source );
  /* Uninitialized data section */
  .tbss (NOLOAD) : ALIGN(4)
  {
     /* This is used by the startup in order to initialize the .bss secion */
    _sbss = .;         /* define a global symbol at bss start */
    __bss_start__ = _sbss;
    *(.tbss .tbss.*)
    . = ALIGN(4);
    PROVIDE( __tbss_end = . );
  } >DTCMRAM

  PROVIDE( __tbss_start = ADDR(.tbss) );
  PROVIDE( __tbss_size = __tbss_end - __tbss_start );
  PROVIDE( __tbss_offset = ADDR(.tbss) - ADDR(.tdata) );

  PROVIDE( __tls_base = __tdata_start );
  PROVIDE( __tls_end = __tbss_end );
  PROVIDE( __tls_size = __tls_end - __tls_base );
  PROVIDE( __tls_align = MAX(ALIGNOF(.tdata), ALIGNOF(.tbss)) );
  PROVIDE( __tls_size_align = (__tls_size + __tls_align - 1) & ~(__tls_align - 1) );
  PROVIDE( __arm32_tls_tcb_offset = MAX(8, __tls_align) );
  PROVIDE( __arm64_tls_tcb_offset = MAX(16, __tls_align) );

  .bss (NOLOAD) : ALIGN(4)
  {
    *(.bss)
    *(.bss*)
    *(COMMON)

      . = ALIGN(4);
    _ebss = .;         /* define a global symbol at bss end */
    __bss_end__ = _ebss;
      PROVIDE( __bss_end = .);
  } >DTCMRAM
  PROVIDE( __non_tls_bss_start = ADDR(.bss) );

  /* 私有CPU诊断窗口，不与DMA共享，写满后才允许读取。 */
  .phase_trace (NOLOAD) : ALIGN(32)
  {
    *(.phase_trace)
    . = ALIGN(32);
  } >RAM

  .dma_buffer (NOLOAD) : ALIGN(32)
  {
    *(.dma_buffer)
    . = ALIGN(32);
  } >RAM_D2

  .bdma_buffer (NOLOAD) : ALIGN(32)
  {
    *(.bdma_buffer)
    . = ALIGN(32);
  } >RAM_D3

  PROVIDE( __bss_start = __tbss_start );
  PROVIDE( __bss_size = __bss_end - __bss_start );

  /* User_heap_stack section, used to check that there is enough RAM left */
  ._user_heap_stack (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >DTCMRAM



  /* Remove information from the standard libraries */
  /DISCARD/ :
  {
    libc.a:* ( * )
    libm.a:* ( * )
    libgcc.a:* ( * )
  }

}
