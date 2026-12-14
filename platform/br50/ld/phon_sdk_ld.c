// *INDENT-OFF*
/*
 * Clean-Slate Linker Script Template for Phon S40 (JL7083F6 / JL708N / br50)
 * Preprocessed out-of-tree into `build-br50/phon_sdk.ld`.
 *
 * Memory Budget Invariants:
 *   - XIP Flash (`code0`): 0x04000100, Dual-Bank slot limit <= 0x0F7000 (988 KB)
 *   - Usable SRAM (`ram0`): 0x00100300..0x0015FEFF = 383 KB (0x05FC00 B), zero PSRAM
 *   - Zero dependency on closed `update.a`, `rcsp_stack.a`, `SpatialAudio.a`,
 *     `SomatosensoryControl.a`, or `lib_eq_design_coeff.a`.
 */

#include "maskrom_stubs.ld"

EXTERN(
_start
#include "phon_used_list.c"
);

UPDATA_SIZE           = 0x100;
UPDATA_BEG            = 0x160000 - UPDATA_SIZE;
UPDATA_BREDR_BASE_BEG = 0x2F0000;

RAM_LIMIT_L           = _MASK_EXPORT_MEM_BEGIN + _MASK_EXPORT_MEM_SIZE; /* 0x100300 */
RAM_LIMIT_H           = UPDATA_BEG;                                     /* 0x15FF00 */
PHY_RAM_SIZE          = RAM_LIMIT_H - RAM_LIMIT_L;                      /* 0x05FC00 (383 KB) */

ISR_BASE              = _IRQ_MEM_ADDR;
ROM_RAM_SIZE          = _MASK_EXPORT_MEM_SIZE;
ROM_RAM_BEG           = _MASK_EXPORT_MEM_BEGIN;

RAM0_BEG              = RAM_LIMIT_L;
RAM0_END              = RAM_LIMIT_H;
RAM0_SIZE             = RAM0_END - RAM0_BEG;

CODE_BEG              = 0x04000100;
PHON_MAX_BANK_CODE     = 0x000F7000;

MEMORY
{
    code0(rx)  : ORIGIN = CODE_BEG,   LENGTH = PHON_MAX_BANK_CODE
    ram0(rwx)  : ORIGIN = RAM0_BEG,   LENGTH = RAM0_SIZE
    dlog0(r)   : ORIGIN = 0x20000000, LENGTH = 0x100000
}

ENTRY(_start)

SECTIONS
{
    . = ORIGIN(ram0);
    .boot_info ALIGN(32):
    {
        *(.boot_info)
        . = ALIGN(128);
    } > ram0

    .irq_stack ALIGN(32):
    {
        _cpu0_sstack_begin = .;
        *(.cpu0_stack)
        _cpu0_sstack_end = .;
        . = ALIGN(4);

        _cpu1_sstack_begin = .;
        *(.cpu1_stack)
        _cpu1_sstack_end = .;
        . = ALIGN(4);
    } > ram0

    os_data_code_start = .;
    .os_data_code ALIGN(4):
    {
        . = ALIGN(4);
        *(.os.data)
        *(.os_port_data)
        *(.os_str)
        *(.os_data)
        . = ALIGN(4);
        *(.os.text.str)
        *(.os.text)
        *(.os_critical_code)
        *(.os_port_code)
        *(.os_port_const)
        *(.os_const)
        *(.os_code)
        . = ALIGN(4);
    } > ram0
    os_data_code_end = .;

    .mmu_tlb ALIGN(0x4000):
    {
        *(.mmu_tlb_segment);
    } > ram0

    .debug_record_ram ALIGN(4):
    {
        . = ALIGN(4);
        *(.debug_record)
        . = ALIGN(4);
    } > ram0

    .data_code ALIGN(32):SUBALIGN(4)
    {
        data_code_pc_limit_begin = .;
        *(.flushinv_icache)
        *(.cache)
        *(.volatile_ram_code)
        . = ALIGN(4);
    } > ram0

    .data_code_z ALIGN(32):SUBALIGN(4)
    {
        . = ALIGN(4);
        *(.chargebox_code)
        *(.movable.stub.1)
        *(.*.text.cache.L1)
        *(.ui_ram)
        *(.math_fast_funtion_code)
        . = ALIGN(4);
        _SPI_CODE_START = .;
        *(.spi_code)
        . = ALIGN(4);
        _SPI_CODE_END = .;
        . = ALIGN(4);
        #include "media/media_lib_data_text.ld"
        . = ALIGN(4);
    } > ram0

    __report_overlay_begin = .;
    overlay_code_begin = .;
    OVERLAY : AT(0x200000) SUBALIGN(4)
    {
        .overlay_init
        {
            *(.rf_init.text.cache.L2)
            . = ALIGN(4);
        }
        .overlay_aec
        {
            aec_code_begin = .;
            *(.aec_mem)
            *(.aec_mux)
            *(.aec_code)
            *(.aec_const)
            *(.dms_code)
            *(.dms_const)
            *(.msbc_enc)
            *(.msbc_code)
            *(.msbc_const)
            *(.cvsd_codec)
            *(.cvsd_code)
            *(.cvsd_const)
            aec_code_end = .;
            aec_code_size = aec_code_end - aec_code_begin;
            . = ALIGN(4);
        }
        .overlay_aac
        {
            aac_dec_code_begin = .;
            *(.bt_aac_dec_code)
            *(.bt_aac_dec_sparse_code)
            aac_dec_code_end = .;
            aac_dec_code_size = aac_dec_code_end - aac_dec_code_begin;
            . = ALIGN(4);
            bt_aac_dec_const_begin = .;
            *(.bt_aac_dec_const)
            *(.bt_aac_dec_sparse_const)
            bt_aac_dec_const_end = .;
            bt_aac_dec_const_size = bt_aac_dec_const_end - bt_aac_dec_const_begin;
            . = ALIGN(4);
            *(.aac_mem)
            *(.aac_ctrl_mem)
            . = ALIGN(4);
        }
    } > ram0

    data_code_pc_limit_end = .;
    __report_overlay_end = .;

    .data ALIGN(32):SUBALIGN(4)
    {
        . = ALIGN(4);
        *(.data_magic)
        *(.data*)
        *(.*.data)
        . = ALIGN(4);
        __a2dp_movable_slot_start = .;
        *(.movable.slot.1);
        __a2dp_movable_slot_end = .;
        . = ALIGN(4);
        app_mode_begin = .;
        KEEP(*(.app_mode))
        app_mode_end = .;
        . = ALIGN(4);
        local_tws_ops_begin = .;
        KEEP(*(.local_tws))
        local_tws_ops_end = .;
        . = ALIGN(4);
        prot_flash_begin = .;
        KEEP(*(.prot_flash))
        prot_flash_end = .;
        . = ALIGN(4);
        #include "btctrler/crypto/data.ld"
        . = ALIGN(4);
    } > ram0

    .bss ALIGN(32):SUBALIGN(4)
    {
        . = ALIGN(4);
        *(.bss)
        *(.*.data.bss)
        . = ALIGN(4);
        *(.*.data.bss.nv)
        . = ALIGN(4);
        *(.volatile_ram)
        *(.btstack_pool)
        *(.mem_heap)
        *(.memp_memory_x)
        . = ALIGN(4);
        *(.usb.data.bss.exchange)
        . = ALIGN(4);
        *(.non_volatile_ram)
        #include "btctrler/crypto/bss.ld"
        . = ALIGN(32);
    } > ram0

    _HEAP_BEGIN = .;
    _HEAP_END   = RAM0_END;

    . = ORIGIN(code0);
    .text ALIGN(4):SUBALIGN(4)
    {
        PROVIDE(text_rodata_begin = .);
        *(.startup.text)
        *(.text)
        *(.*.text)
        *(.*.text.const)
        *(.*.text.const.cache.L2)
        *(.*.text.cache.L2*)
        . = ALIGN(4);

        update_target_begin = .;
        PROVIDE(update_target_begin = .);
        KEEP(*(.update_target))
        update_target_end = .;
        PROVIDE(update_target_end = .);
        passive_update_fun_begin = .;
        passive_update_fun_end = .;
        . = ALIGN(4);

        gsensor_dev_begin = .;
        KEEP(*(.gsensor_dev))
        gsensor_dev_end = .;
        imusensor_dev_begin = .;
        KEEP(*(.imusensor_dev))
        imusensor_dev_end = .;
        hrsensor_dev_begin = .;
        KEEP(*(.hrsensor_dev))
        hrsensor_dev_end = .;
        storage_device_begin = .;
        KEEP(*(.storage_device))
        storage_device_end = .;
        . = ALIGN(4);
        key_ops_begin = .;
        KEEP(*(.key_operation))
        key_ops_end = .;
        key_callback_begin = .;
        KEEP(*(.key_cb))
        key_callback_end = .;
        . = ALIGN(4);

        *(.LOG_TAG_CONST*)
        *(.rodata*)
        . = ALIGN(4);
        PROVIDE(text_rodata_end = .);

        clock_critical_handler_begin = .;
        KEEP(*(.clock_critical_txt))
        clock_critical_handler_end = .;

        chargestore_handler_begin = .;
        KEEP(*(.chargestore_callback_txt))
        chargestore_handler_end = .;

        . = ALIGN(4);
        app_msg_handler_begin = .;
        KEEP(*(.app_msg_handler))
        app_msg_handler_end = .;
        app_msg_prob_handler_begin = .;
        KEEP(*(.app_msg_prob_handler))
        app_msg_prob_handler_end = .;

        wireless_trans_ops_begin = .;
        KEEP(*(.wireless_trans))
        wireless_trans_ops_end = .;
        . = ALIGN(4);
        connected_sync_channel_begin = .;
        KEEP(*(.connected_call_sync))
        connected_sync_channel_end = .;
        . = ALIGN(4);
        conn_sync_call_func_begin = .;
        KEEP(*(.connected_sync_call_func))
        conn_sync_call_func_end = .;
        . = ALIGN(4);
        conn_data_trans_stub_begin = .;
        KEEP(*(.conn_data_trans_stub))
        conn_data_trans_stub_end = .;

        . = ALIGN(4);
        app_charge_handler_begin = .;
        KEEP(*(.app_charge_handler.0))
        KEEP(*(.app_charge_handler.1))
        app_charge_handler_end = .;

        . = ALIGN(4);
        scene_ability_begin = .;
        KEEP(*(.scene_ability))
        scene_ability_end = .;

        #include "media/framework/section_text.ld"

        . = ALIGN(4);
        tool_interface_begin = .;
        KEEP(*(.tool_interface))
        tool_interface_end = .;

        . = ALIGN(4);
        effects_online_adjust_begin = .;
        KEEP(*(.effects_online_adjust))
        effects_online_adjust_end = .;

        . = ALIGN(4);
        tws_tone_cb_begin = .;
        KEEP(*(.tws_tone_callback))
        tws_tone_cb_end = .;

        . = ALIGN(4);
        vm_reg_id_begin = .;
        KEEP(*(.vm_manage_id_text))
        vm_reg_id_end = .;

        *(.opcore_table_maskrom)
        *(.bfilt_table_maskroom)
        *(.bfilt_code)
        *(.bfilt_const)

        . = ALIGN(4);
        __VERSION_BEGIN = .;
        KEEP(*(.sys.version))
        __VERSION_END = .;
        *(.noop_version)
        . = ALIGN(4);

        __a2dp_text_cache_L2_start = .;
        *(.movable.region.1);
        . = ALIGN(4);
        __a2dp_text_cache_L2_end = .;
        . = ALIGN(4);

        #include "btctrler/crypto/text.ld"
        #include "btctrler/btctler_lib_text.ld"

        . = ALIGN(4);
        _record_handle_begin = .;
        PROVIDE(record_handle_begin = .);
        KEEP(*(.debug_record_handle_ops))
        _record_handle_end = .;
        PROVIDE(record_handle_end = .);

        /* Match the SDK's XIP bounds for ICU/DCU prefetch around raw NOR access. */
        . = ALIGN(4);
        _SPI_CODE_START = .;
        *(.spi_code)
        . = ALIGN(4);
        _SPI_CODE_END = .;

        . = ALIGN(32);
    } > code0

    . = ORIGIN(dlog0);
    .dlog_data ALIGN(4):SUBALIGN(4)
    {
        KEEP(*(.dlog.rodata.head))
        . = ALIGN(0x100);
        dlog_str_tab_seg_begin = .;
        dlog_str_tab_seg0_begin = .;
        dlog_str_tab_seg1_begin = .;
        dlog_str_tab_seg2_begin = .;
        dlog_str_tab_seg3_begin = .;
        dlog_str_tab_seg4_begin = .;
        dlog_str_tab_seg5_begin = .;
        dlog_str_tab_seg6_begin = .;
        dlog_str_tab_seg7_begin = .;
        *(.dlog.rodata.str_tab*)
        dlog_str_tab_seg_end = .;
        . = ALIGN(32);
        dlog_str_seg_begin = .;
        *(.dlog.rodata.string*)
        dlog_str_seg_end = .;
    } > dlog0
}

#include "btstack/btstack_lib.ld"
#include "driver/cpu/br50/driver_lib.ld"
#include "media/media_lib.c"
#include "utils/utils_lib.ld"
#include "cvp/audio_cvp_lib.ld"
#include "system/port/br50/system_lib.ld"

boot_info_addr     = ADDR(.boot_info);
boot_info_size     = SIZEOF(.boot_info);
text_begin         = ADDR(.text);
text_size          = SIZEOF(.text);
text_end           = text_begin + text_size;
bss_begin          = ADDR(.bss);
bss_size           = SIZEOF(.bss);
bss_end            = bss_begin + bss_size;
data_addr          = ADDR(.data);
data_begin         = text_begin + text_size;
data_size          = SIZEOF(.data);
data_code_addr     = ADDR(.data_code);
data_code_begin    = data_begin + data_size;
data_code_size     = SIZEOF(.data_code);
os_data_code_addr  = ADDR(.os_data_code);
os_data_code_begin = data_code_begin + data_code_size;
os_data_code_size  = SIZEOF(.os_data_code);
mmu_tlb_addr       = ADDR(.mmu_tlb);
data_code_z_addr   = ADDR(.data_code_z);
data_code_z_begin  = os_data_code_begin + os_data_code_size;
data_code_z_size   = SIZEOF(.data_code_z);
bank_code_load_addr = data_code_z_begin;
common_code_run_addr = data_code_z_addr;

init_addr          = ADDR(.overlay_init);
init_begin         = data_code_z_begin + data_code_z_size;
init_size          = SIZEOF(.overlay_init);
aec_addr           = ADDR(.overlay_aec);
aec_begin          = init_begin + init_size;
aec_size           = SIZEOF(.overlay_aec);
aac_addr           = ADDR(.overlay_aac);
aac_begin          = aec_begin + aec_size;
aac_size           = SIZEOF(.overlay_aac);

dlog_exception_data_start_addr = 0;
dlog_log_data_start_addr       = 0;

PROVIDE(HEAP_BEGIN = _HEAP_BEGIN);
PROVIDE(HEAP_END   = _HEAP_END);
_MALLOC_SIZE       = _HEAP_END - _HEAP_BEGIN;
PROVIDE(MALLOC_SIZE = _MALLOC_SIZE);

PHON_STATIC_SRAM_USED = _HEAP_BEGIN - RAM0_BEG;
ASSERT(mmu_tlb_addr <= 0x104000, ".os_data_code overflowed past 0x104000 MMU TLB boundary!");
ASSERT(text_size < PHON_MAX_BANK_CODE, "XIP text_size exceeds passive Dual-Bank slot limit (988 KB)!");
ASSERT(_SPI_CODE_START >= text_begin && _SPI_CODE_END <= text_end, "NOR prefetch bounds must be in XIP text!");
ASSERT(PHON_STATIC_SRAM_USED < 0x05FC00, "Static SRAM exceeds 383 KB usable budget!");
ASSERT(MALLOC_SIZE >= 0x8000, "Remaining dynamic heap space < 32 KB!");
