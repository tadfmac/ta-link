/*
 * Programmed by Claude Code
 * Copyright 2026 D.F.Mac. @TripArts Music
 * SPDX-License-Identifier: Apache-2.0
 *
 * Renames the public core functions so that a second TLE ("B") can be linked into the same test program
 * (the core keeps its state in static variables). Used with: cc -include tl_rename_b.h -c ../src/ta_link.c
 */
#ifndef TL_RENAME_B_H
#define TL_RENAME_B_H
#define tl_announce_busy tlb_announce_busy
#define tl_channel_move tlb_channel_move
#define tl_clear_stats tlb_clear_stats
#define tl_event_log tlb_event_log
#define tl_get_channel tlb_get_channel
#define tl_get_limits tlb_get_limits
#define tl_get_stats tlb_get_stats
#define tl_hal_event tlb_hal_event
#define tl_hal_tx_status tlb_hal_tx_status
#define tl_init tlb_init
#define tl_input tlb_input
#define tl_now tlb_now
#define tl_peer_add tlb_peer_add
#define tl_peer_del tlb_peer_del
#define tl_peer_info tlb_peer_info
#define tl_peer_set_sec tlb_peer_set_sec
#define tl_peer_stats tlb_peer_stats
#define tl_peer_stats_reset tlb_peer_stats_reset
#define tl_peer_tack tlb_peer_tack
#define tl_sec_idle tlb_sec_idle
#define tl_sec_rekey tlb_sec_rekey
#define tl_send tlb_send
#define tl_set_ack_after_recv tlb_set_ack_after_recv
#define tl_set_channel tlb_set_channel
#define tl_set_hw_ack tlb_set_hw_ack
#define tl_set_hw_result_late tlb_set_hw_result_late
#define tl_set_slot_reserve tlb_set_slot_reserve
#define tl_set_tack tlb_set_tack
#define tl_timer_fire tlb_timer_fire
#define tl_test_sec_force tlb_test_sec_force
#define tl_test_ctr_add tlb_test_ctr_add
#endif
