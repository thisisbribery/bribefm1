/* SPDX-License-Identifier: GPL-3.0-only */
/* BLE_TEST=1: in bribe_face.c's place. No smiley, no pictures (its 28 KB of flash are the Bluetooth's): the waiting page stays up.
 * What the Deluge is told of the load goes on as it was. */
uint32_t bm_shown;
static uint32_t load_told(void)
{
    uint32_t f = irq_save(), m = load_said;
    load_said = 0;
    irq_restore(f);
    return m / (LOAD_RUN * (HALF_FRAMES * 544u) / 1000u);
}
static void bf_buttons(void) {}
static int bribe_face(int busy) { (void)busy; return 0; }
