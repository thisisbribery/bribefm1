/* SPDX-License-Identifier: GPL-3.0-only */
/* Bribe Link SAT (Bribeluge): the four parts as the Deluge's. A Program Change loads a patch into its channel's part; the
 * knob CCs move the sound around the patch: 64 is the patch as made, 127 the control's top, 0 its bottom. So a patch
 * change keeps the Deluge's knobs where they are and still sounds like the patch. Main loop only. */
static void sat_apply(uint32_t tr, uint32_t k)
{
    if (k < 11u)
        sat_apply_par(tr, k);
    else {                                               /* glide: the part's, and in the patch's bytes (fmg_glide_sync reads them) */
        uint32_t v = sat_value(tr, k);
        uint8_t s[FG_SIZE];
        trk[tr].p[P_GLIDE] = (int16_t)v;
        memcpy(s, fmini_patch[tr], FG_SIZE);
        s[FG_GLID] = (uint8_t)v;
        s[FG_SW2] = (uint8_t)(v ? s[FG_SW2] | FT_GLIDE : s[FG_SW2] & ~(uint32_t)FT_GLIDE);
        fmini_set_patch(tr, s);
    }
}
/* slot s into part tr: the sound only, no arpeggiator (the Deluge has one) */
static void sat_load(uint32_t tr, uint32_t s)
{
    static const uint8_t SAT_LOADS[10] = {P_E0, P_E1, P_E2, P_ATK, P_DEC, P_SUS, P_REL, P_E3, P_E4, P_E5};
    track_t *t = &trk[tr];
    uint32_t k;
    if (s >= FMINI_NSLOT)
        return;
    t->user = 0;
    apply_preset_to(t, s);
    t->p[P_E7] = (int16_t)s;
    fa_factory_extras(t, s);
    fm_vel_sens = 1;                                     /* the Deluge's velocities count, on every part */
    t->p[P_AMODE] = 0;
    t->p[P_PAN] = 0;
    t->p[P_SPRD] = 0;
    fmini_poll();
    for (k = 0; k < 10u; k++)
        sat_base[tr][k] = (uint8_t)clamp(t->p[SAT_LOADS[k]], 0, 127);
    sat_base[tr][10] = (uint8_t)(FMINI_FREL(t) & 127);
    sat_base[tr][11] = (fmini_patch[tr][FG_SW2] & FT_GLIDE) ? fmini_patch[tr][FG_GLID] & 127u : 0u;
    t->p[P_GLIDE] = sat_base[tr][11];                    /* (the app only does this for the part on its screen) */
    for (k = 0; k < SAT_NCC; k++)
        if (sat_knob[tr][k] && sat_knob[tr][k] != 65u)
            sat_apply(tr, k);
}
static void sat_poll(void)
{
    uint32_t tr, k, cc, slot;
    for (tr = 0; tr < NPART; tr++)
        for (;;) {
            fm1_irq_off();
            slot = sat_slot_req[tr];
            cc = sat_cc_req[tr];
            sat_slot_req[tr] = sat_cc_req[tr] = 0;
            if (!slot && !cc && sat_wait[tr] == 1u)
                sat_wait[tr] = 2;                        /* the patch is in, and the knobs sent after it: the notes that waited */
            fm1_irq_on();
            if (!slot && !cc)
                break;
            for (k = 0; k < SAT_NCC; k++)
                if ((cc >> k) & 1u)
                    sat_knob[tr][k] = (uint8_t)(sat_ccv[tr][k] + 1u);
            if (slot)
                sat_load(tr, slot - 1u);                 /* (with the knobs that came with it) */
            else
                for (k = 0; k < SAT_NCC; k++)
                    if ((cc >> k) & 1u)
                        sat_apply(tr, k);
        }
}
