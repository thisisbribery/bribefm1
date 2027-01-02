/* SPDX-License-Identifier: GPL-3.0-only */
/* BRIBE_ONLY=1 (tools/build.py): the FM-1 as the Deluge's voice machine and nothing else. No synth, sequencer, editor
 * or pages of its own: this file is the power-on, the main loop and the screen in place of main.c's, and audio.c feeds
 * the USB stream alone. What nothing reaches any more, the linker drops.
 * Kept whole: the update path (ota.c, the loader), OCT- + OCT+ held 5 s = UBOOT, the failed-boot guard, the crash screen.
 * The settings and presets saved in the flash are neither read nor written: the other firmware finds them as they were.
 * Included by felucca.c instead of fmini_app.c, before main.c. */
static void bo_text(uint32_t y, const char *s, uint32_t col) { draw_text_box(0, y, 240, &AF_M, s, col, 1); }

static void bo_wait_page(void)
{
    lcd_fill(0, 0, 240, 240, T_BG);
    bo_text(92, "BRIBEFM1", T_THEME);
#if BLE_TEST
    bo_text(124, !(bribe_ever && fm1_ms - bribe_heard_at < 500u) ? "WAITING FOR DELUGE" : "DELUGE CONNECTED", T_TEXT);
    if (con_ble_up)
        bo_text(148, glass_listening() ? "GLASS ON BLUETOOTH" : "BLUETOOTH READY", T_TEXT);
#else
    bo_text(124, "WAITING FOR DELUGE", T_TEXT);
#endif
}

static void fm1_beat_restart(void)                      /* (hal/fm1_beat.h) */
{
    bootguard.pending = 0;                              /* not a failed start: both cores again */
    fm1_reboot();
}

static void fm1_main(void)
{
    uint32_t f, held = 0, shown = 0, drawn = 0, batt_at = 0;
    f = irq_save();
    flash_ok = FL_JEDEC_OK(FL_FAR(fl_jedec_ram)());     /* the expected 1 MiB part, else no updates over USB-MIDI */
    if (!bootguard.failed) {                            /* 360 MHz, the supply first. Not after a failed start: that one */
        fm1_supply();                                   /* goes on at whatever clock the boot loader left */
        if (fm1_supply_is[0] == 7u && fm1_supply_is[1] == 15u)
            fm1_clock_360();
        else
            fm1_clock_did = -2;
    } else
        fm1_clock_did = -2;
    irq_restore(f);
    if (flash_ok) {
        fl_plain_window_init();
        ota_boot_cleanup();                             /* staging area left by an update */
    }
    ux.bg = 0;
    ux.text = swap16(0xFFFFu);
    ux.theme = swap16(0xFEA0u);                         /* the smiley's yellow */
    lcd_init();
    if (felucca_dbg.magic != DBG_MAGIC) {
        memset(&felucca_dbg, 0, sizeof felucca_dbg);
        felucca_dbg.magic = DBG_MAGIC;
    }
    felucca_dbg.boots++;
    felucca_dbg.max_us = felucca_dbg.in_audio = felucca_dbg.late = 0;
    felucca_dbg.prev_stage = felucca_dbg.stage;
    felucca_dbg.prev_frames = felucca_dbg.ui_frames;
    felucca_dbg.prev_rst = fm1_boot.p3_rst;
    fm1_input_init();
    fm1_beat_boot(fm1_boot.p3_rst);
    fm1_adc_init();
    if (!bootguard.failed) {                            /* the second core: always, but after a failed boot */
        fm1_guard_pc_open();
        fm1_cpu1_start();
        fm1_guard_enable(FM1_GUARD_PC);
    }
    master_boot();                                      /* the MASTER knob: our own output's volume */
    bribe_reset(0);                                     /* (C++ initialisers don't run: the voice limits are set here) */
    audio_init();
    usb_start();
    timer5_start();
    fm1_guard_lock_top();
    fm1_irq_enable_all();
    bo_wait_page();
    for (;;) {
        uint32_t m = fm1_ms;
        fm1_wdt_feed();
        usb_retry(fm1_ms);
        if (fm1_ms > 30000u && bootguard.pending)       /* a crash or hang in the first 30 s counts */
            bootguard.pending = bootguard.failed = 0;
        if ((fm1_in.buttons & FM1_OCT_BOTH) != FM1_OCT_BOTH)
            held = fm1_ms;
        if (usb.uboot_req || fm1_ms - held > 5000u) {   /* the soft key (SysEx), or OCT- + OCT+ held 5 s */
            fm1_audio_stop();
            lcd_fill(0, 0, 240, 240, T_BG);
            bo_text(110, "UBOOT", T_THEME);
            fm1_delay_ms(20);
            usb_detach();
            fm1_delay_ms(30);
            bootguard.pending = 0;
            fm1_enter_uboot();
        }
        bribe_service();
#if GLASS
        glass_service();
#endif
        master_poll();
        if (fm1_ms - batt_at >= 1000u) {
            int32_t b = fm1_adc_read(FM1_ADC_BATT);
            batt_at = fm1_ms;
            if (b > 0) {
                fm1_hang.batt_now = (uint32_t)b;
                if (!fm1_hang.batt_min || (uint32_t)b < fm1_hang.batt_min)
                    fm1_hang.batt_min = (uint32_t)b;
            }
        }
        ota_service();                                  /* M-UPGRADE handshake */
        if (usb.ota_req) {                              /* M-UPGRADE upgrade command */
            usb.ota_req = 0;
            if (flash_ok)
                ota_session();                          /* returns only if nothing was committed */
            shown = drawn = 0;
        }
#if FELUCCA_CDC
        cdc_task();
#endif
        felucca_dbg.ui_frames++;
        ui.force = 0;
        bf_buttons();
        if (bribe_face(0))
            shown = 1;
        else if (shown || !drawn)
            bo_wait_page(), shown = 0;
        drawn = 1;
#if GLASS
        {
            static uint32_t said;
            uint32_t is = 1u | (bribe_ever && fm1_ms - bribe_heard_at < 500u) << 1 | (uint32_t)con_ble_up << 2 |
                          (con_ble_up && glass_listening()) << 3;
            if (is != said && !shown)                   /* (the screens say it themselves: bribe_face.c bf_glass) */
                bo_wait_page();
            said = is;
        }
#endif
        while (fm1_ms - m < 15u)
            ;
    }
}
