/*
 * Copyright 2024-2026 Scramble Tools
 * License: MIT
 *
 * SPDX-License-Identifier: MIT
 *
 * ESP_AVB MRP — Multiple Registration Protocol family
 *
 * File sections (the file collapses what would otherwise be mrp.c +
 * msrp.c + mvrp.c into one translation unit; the sectioning is the
 * boundary):
 *
 *   §1–§5  Generic MRP state machines (Applicant, Registrar,
 *          LeaveAll, PeriodicTransmission) and timers, the
 *          3-packed-event codec, and the MRPDU envelope encoder.
 *          Mode-agnostic; the same code drives endpoint and bridge.
 *          Per IEEE 802.1Q-2018 §10.
 *
 *   §6     MSRP application — endpoint origination, listener
 *          bookkeeping, admission, bridge MAP. Per §35.
 *
 *   §7     MVRP application (VLAN registration). Per §11.
 *
 *   §8     MAAP (Multicast Address Acquisition) — co-located here
 *          for historical reasons; uses AVTP transport, not MRP.
 *
 * Renamed from msrp.c in the MRP-refactor. The MSRP application code
 * stays in this file; the generic MRP SMs are being added alongside
 * the existing direct-call MSRP TX/RX path, and the latter is being
 * cut over to the SMs incrementally.
 *
 * Bridge-only admission control (the 75 % link-rate cap per SR class)
 * is excluded from endpoint builds via CONFIG_ESP_AVB_ROLE_BRIDGE.
 */

#include "avb.h"
#include "avbbridge.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"

/* True while the endpoint runs AVB Lite (set by mrp_lite_enter, cleared
 * by mrp_lite_exit), for helpers that have no state argument. */
static bool s_mrp_lite;

/* ===== §1  Generic MRP state machines =====
 *
 * IEEE 802.1Q-2018 §10.7. Per-attribute Applicant + Registrar.
 *
 * Convention: the [sJ] optional send from observer states (relevant
 * only in point-to-point Ethernet links) is treated as a no-op here.
 * AVB SoftAP, Wi-Fi STA, and shared-media Ethernet are all "shared"
 * media from the MRP point of view; only true p2p links benefit from
 * the optional send.
 */

/* LeaveTimer per §10.7.11. Spec mandates 600 ms < LV < 1.4 s; we use
 * 1 s. Per-attribute, runs on the Registrar side. */
#define MRP_LEAVE_TIMER_US (1000 * 1000)

/* §10.7.7 Table 10-3 — Applicant SM transitions.
 *
 * State naming key: V_=Very anxious, A_=Anxious, Q_=Quiet, L_=Leaving;
 * _O=Observer, _P=Passive, _N=New, _A=Active, _L=Leaving.
 *
 * Action codes: sN=send New, sJ=send JoinIn or JoinMt (resolved at
 * encode time from the Registrar state), sL=send Lv. */
void mrp_applicant_step(mrp_sm_state_t *sm, mrp_event_e ev) {
  mrp_applicant_state_e s = sm->applicant;
  mrp_applicant_state_e next = s;
  mrp_tx_action_e tx = sm->pending_tx;

  switch (ev) {
    /* ----- Local-origin events (from application via mrp_declare_*) ----- */

  case mrp_event_new: /* New! — local declares fresh registration */
    /* From any state → VN (very anxious to send New). */
    next = mrp_applicant_vn;
    break;

  case mrp_event_join: /* Join! — local declares (already-known) attr */
    switch (s) {
    case mrp_applicant_vo:
      next = mrp_applicant_vp;
      break;
    case mrp_applicant_la:
      next = mrp_applicant_vp;
      break; /* cancel leave */
    case mrp_applicant_lo:
      next = mrp_applicant_vp;
      break;
    case mrp_applicant_ao:
      next = mrp_applicant_ap;
      break;
    case mrp_applicant_qo:
      next = mrp_applicant_qp;
      break;
    default:
      break; /* VP, VN, AN, AA, QA, AP, QP unchanged */
    }
    break;

  case mrp_event_lv: /* Lv! — local withdraws registration */
    switch (s) {
    case mrp_applicant_vo:
      next = mrp_applicant_lo;
      break;
    case mrp_applicant_vp:
      next = mrp_applicant_vo;
      break;
    case mrp_applicant_vn:
      next = mrp_applicant_lo;
      break;
    case mrp_applicant_an:
      next = mrp_applicant_lo;
      break;
    case mrp_applicant_aa:
      next = mrp_applicant_la;
      break;
    case mrp_applicant_qa:
      next = mrp_applicant_la;
      break;
    case mrp_applicant_ap:
      next = mrp_applicant_ao;
      break;
    case mrp_applicant_qp:
      next = mrp_applicant_qo;
      break;
    default:
      break; /* LA, LO, AO, QO unchanged */
    }
    break;

    /* ----- Peer-receive events (decoded from inbound 3pe vectors) ----- */

  case mrp_event_r_new:
    /* rNew is consumed by the Registrar; Applicant is unaffected
     * per §10.7.7 — except in some implementations rNew makes us
     * anxious too, but the standard table says no Applicant change. */
    break;

  case mrp_event_r_join_in: /* peer is registered with us */
    switch (s) {
    case mrp_applicant_vo:
      next = mrp_applicant_ao;
      break;
    case mrp_applicant_vp:
      next = mrp_applicant_ap;
      break;
    case mrp_applicant_aa:
      next = mrp_applicant_qa;
      break;
    case mrp_applicant_ao:
      next = mrp_applicant_qo;
      break;
    case mrp_applicant_ap:
      next = mrp_applicant_qp;
      break;
    default:
      break; /* VN/AN/QA/LA/QO/QP/LO unchanged */
    }
    break;

  case mrp_event_r_in: /* peer In (we already see them, no JoinMt) */
    /* Only relevant on point-to-point: AA → QA. Otherwise no-op. */
    if (s == mrp_applicant_aa) {
      next = mrp_applicant_qa;
    }
    break;

  case mrp_event_r_join_mt: /* peer Joined but their Registrar saw empty */
    /* Applicant becomes anxious so we re-declare and they re-register. */
    if (s == mrp_applicant_qa) {
      next = mrp_applicant_aa;
    }
    break;

  case mrp_event_r_mt: /* peer Mt — registration was empty */
    if (s == mrp_applicant_qa) {
      next = mrp_applicant_aa; /* re-declare to populate peer */
    }
    break;

  case mrp_event_r_lv:
  case mrp_event_r_la: /* peer is leaving / asked everyone to re-declare */
    switch (s) {
    case mrp_applicant_vo:
      next = mrp_applicant_lo;
      break;
    case mrp_applicant_an:
      next = mrp_applicant_vn;
      break;
    case mrp_applicant_aa:
      next = mrp_applicant_vp;
      break;
    case mrp_applicant_qa:
      next = mrp_applicant_vp;
      break;
    case mrp_applicant_ao:
      next = mrp_applicant_lo;
      break;
    case mrp_applicant_qo:
      next = mrp_applicant_lo;
      break;
    case mrp_applicant_ap:
      next = mrp_applicant_vp;
      break;
    case mrp_applicant_qp:
      next = mrp_applicant_vp;
      break;
    case mrp_applicant_lo:
      next = mrp_applicant_vo;
      break;
    default:
      break; /* VP, VN, LA unchanged */
    }
    break;

    /* ----- Timer-driven events ----- */

  case mrp_event_tx:    /* JoinTimer fired — encode + transmit pending event */
  case mrp_event_tx_la: /* tx! coincident with LeaveAll TX (same effect for
                         * the Applicant; LeaveAll is handled at envelope
                         * level) */
    switch (s) {
    case mrp_applicant_vp:
      next = mrp_applicant_aa;
      tx = mrp_tx_join; /* [sJ] in tx!; sJ in txLA! — emit either way */
      break;
    case mrp_applicant_vn:
      next = mrp_applicant_an;
      tx = mrp_tx_new;
      break;
    case mrp_applicant_an:
      next = mrp_applicant_qa;
      tx = mrp_tx_new;
      break;
    case mrp_applicant_aa:
      next = mrp_applicant_qa;
      tx = mrp_tx_join;
      break;
    case mrp_applicant_la:
      next = mrp_applicant_vo;
      tx = mrp_tx_leave; /* §10.7.7 LA → VO sL: active leave, definitely TX */
      break;
    case mrp_applicant_lo:
      /* §10.7.7 LO → VO [s]: optional send on shared media. AVB
       * operates on shared Ethernet / Wi-Fi (never point-to-point),
       * so we suppress to avoid noisy observer-state Lv emissions
       * after every LeaveAll cycle. State transition still occurs. */
      next = mrp_applicant_vo;
      break;
    case mrp_applicant_qa:
      /* tx! is a no-op (quiet); txLA! does sJ to re-confirm. */
      if (ev == mrp_event_tx_la) {
        next = mrp_applicant_aa;
        tx = mrp_tx_join;
      }
      break;
    /* The passive states declare too. AP does sJ on tx! and txLA!, QP
     * on txLA! (its tx! In is optional). Treated as observers, a
     * declaration that heard the peer's JoinIn while VP went silent:
     * periodic! moves QP only to AP, so nothing renewed it but the
     * Join that answers the peer's next LeaveAll. */
    case mrp_applicant_ap:
      next = mrp_applicant_qa;
      tx = mrp_tx_join;
      break;
    case mrp_applicant_qp:
      if (ev == mrp_event_tx_la) {
        next = mrp_applicant_qa;
        tx = mrp_tx_join;
      }
      break;
    /* Observer states: [sJ] is optional, treat as no-op on shared media. */
    default:
      break;
    }
    break;

  case mrp_event_periodic: /* PeriodicTransmission timer fired */
    /* Per §10.7.9 — Quiet states re-arm to Anxious to drive re-TX. */
    if (s == mrp_applicant_qa)
      next = mrp_applicant_aa;
    else if (s == mrp_applicant_qo)
      next = mrp_applicant_ao;
    else if (s == mrp_applicant_qp)
      next = mrp_applicant_ap;
    break;

  case mrp_event_leave_timer:
    /* Registrar-only event; no Applicant effect. */
    break;
  }

  sm->applicant = next;
  sm->pending_tx = tx;
}

/* §10.7.8 Table 10-4 — Registrar SM transitions.
 *
 * IN: peer's declaration is currently registered.
 * LV: peer's declaration is being torn down (LeaveTimer running);
 *     reverts to IN if peer re-declares, or to MT on timer expiry.
 * MT: no peer registration. */
void mrp_registrar_step(mrp_sm_state_t *sm, mrp_event_e ev) {
  mrp_registrar_state_e r = sm->registrar;
  mrp_registrar_state_e next = r;
  int64_t leave_timer = sm->leave_timer_us;

  switch (ev) {
  case mrp_event_r_new:
  case mrp_event_r_join_in:
  case mrp_event_r_join_mt:
  case mrp_event_r_in:
    /* All Join-bearing receive events register the peer per §10.7.8
     * Table 10-4. rJoinIn vs rJoinMt differ only in the *sender's*
     * Registrar state — both encode an active Join action that the
     * receiver must register. rIn is informational (sender Applicant
     * in observer state, but Registrar IN) — register too, since the
     * peer has the attribute. From any state → IN, cancel LeaveTimer. */
    next = mrp_registrar_in;
    leave_timer = 0;
    break;

  case mrp_event_r_mt:
    /* rMt is purely informational: sender's Applicant is in observer
     * state and their Registrar is empty. Not a Join, not a Leave;
     * leave our Registrar where it is. */
    break;

  case mrp_event_r_lv:
  case mrp_event_r_la:
    /* Peer (or LeaveAll) says go away. From IN, enter LV and start
     * the LeaveTimer. From MT, stay MT. From LV, restart the timer. */
    if (r == mrp_registrar_in || r == mrp_registrar_lv) {
      next = mrp_registrar_lv;
      leave_timer = esp_timer_get_time() + MRP_LEAVE_TIMER_US;
    }
    break;

  case mrp_event_leave_timer:
    /* LeaveTimer expired while in LV → go MT. */
    if (r == mrp_registrar_lv) {
      next = mrp_registrar_mt;
      leave_timer = 0;
    }
    break;

  /* Local-origin and tx! events don't affect the Registrar. */
  case mrp_event_new:
  case mrp_event_join:
  case mrp_event_lv:
  case mrp_event_tx:
  case mrp_event_tx_la:
  case mrp_event_periodic:
    break;
  }

  sm->registrar = next;
  sm->leave_timer_us = leave_timer;
}

/* Map a decoded 3pe component (0..5) to the matching peer event.
 * The 3pe encoding (§10.8.2.10) packs three attribute events into one
 * octet: V = e1*36 + e2*6 + e3, where each e is 0..5. */
static mrp_event_e mrp_3pe_to_event(int pe_val) {
  switch (pe_val) {
  case 0:
    return mrp_event_r_new;
  case 1:
    return mrp_event_r_join_in;
  case 2:
    return mrp_event_r_in;
  case 3:
    return mrp_event_r_join_mt;
  case 4:
    return mrp_event_r_mt;
  case 5:
    return mrp_event_r_lv;
  default:
    return mrp_event_r_mt; /* malformed; treat as no-op-ish */
  }
}

/* Convenience: step both Applicant and Registrar with the same event. */
static void mrp_sm_step(mrp_sm_state_t *sm, mrp_event_e ev) {
  mrp_applicant_step(sm, ev);
  mrp_registrar_step(sm, ev);
}

/* §1b — per-port MRP timers per IEEE 802.1Q-2018 §10.7.11.
 * mrp_port_tick() advances them and sets tx-pending / LeaveAll-pending
 * flags; §6 iterates the attribute tables on dispatch. */

#define MRP_JOIN_TIMER_US (200 * 1000)           /* §10.7.11 JoinTime */
#define MRP_LEAVEALL_TIMER_US (10 * 1000 * 1000) /* §10.7.11 LeaveAllTime */
#define MRP_PERIODIC_TIMER_US (1 * 1000 * 1000)  /* §10.7.9  PeriodicTime */
/* Wi-Fi efficiency cut #2: a LeaveAll burst transmits one MRPDU per
 * attribute on the port and triggers re-declarations on every peer.
 * On Wi-Fi this is expensive (airtime ∝ table size, no concurrency
 * with audio frames). Triple the spec floor to 30 s and widen jitter
 * to 30 s, so the burst lands at 30–60 s instead of 10–15 s. Still
 * well within the spec's permissive upper bound (§10.7.11 allows
 * implementer-chosen LeaveAllTime ≥ 600 ms). */
#define MRP_LEAVEALL_TIMER_WIFI_US (30 * 1000 * 1000)
#define MRP_LEAVEALL_JITTER_WIFI_US (30 * 1000 * 1000)

/* Forward decl — definition in §6c (after the attribute tables). */
void mrp_tx_flush_port(avb_state_s *state, int port);

/* Spec-allowed jitter spread for LeaveAllTime: 10 s ≤ T ≤ 15 s on
 * wired ports; 30 s ≤ T ≤ 60 s on Wi-Fi (cut #2 above). Returns an
 * absolute monotonic-µs expiry. */
static int64_t mrp_leaveall_next_expiry_us(const avb_port_s *p, bool lite) {
  uint32_t base = MRP_LEAVEALL_TIMER_US;
  uint32_t jitter_span = 5 * 1000 * 1000;
  /* AVB Lite peers age declarations out at 16 s, so the redeclaration
   * this timer drives stays at 10 to 15 s on every medium. */
  if (p->medium == avb_port_medium_wifi_ftm && !lite) {
    base = MRP_LEAVEALL_TIMER_WIFI_US;
    jitter_span = MRP_LEAVEALL_JITTER_WIFI_US;
  }
  uint32_t jitter_us = (uint32_t)(esp_random() % jitter_span);
  return esp_timer_get_time() + base + jitter_us;
}

/* JoinTimer: random within 0..JoinTime per §10.7.4.3 to avoid collisions
 * on shared media. Returns absolute monotonic-µs expiry. */
static int64_t mrp_join_next_expiry_us(void) {
  uint32_t jitter_us = (uint32_t)(esp_random() % MRP_JOIN_TIMER_US);
  return esp_timer_get_time() + jitter_us;
}

/* Initialize per-port MRP timer state. Called at port bring-up. */
void mrp_port_init(avb_state_s *state, int port) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return;
  avb_port_s *p = &state->port[port];
  p->mrp_join_timer_us = 0; /* disarmed; armed when first sm->pending_tx set */
  p->mrp_leaveall_timer_us = mrp_leaveall_next_expiry_us(p, state->avb_lite);
  p->mrp_periodic_timer_us = esp_timer_get_time() + MRP_PERIODIC_TIMER_US;
  p->mrp_leaveall_tx_pending = false;
}

/* LeaveTimer dispatch helper — implementation after the §6/§7
 * attribute tables it walks. Returns true if any Registrar fired. */
static bool mrp_port_dispatch_leave_timers(avb_state_s *state, int port,
                                           int64_t now);
static void mrp_port_dispatch_periodic(int port);
/* AVB Lite declaration timing, defined after the TX flush helpers. */
static bool mrp_lite_flush(avb_state_s *state, int port, int64_t now);
static void mrp_lite_redeclare_all(int port, int64_t now);
/* A station's own LeaveAll applied to its Registrars, defined after the
 * attribute tables. */
static void mrp_station_self_leaveall(int port);
/* Held-off Talker Advertise declarations, made once their hold-off ends,
 * defined after the declare helpers. */
static bool mrp_talker_release_held(avb_state_s *state, int port,
                                    int64_t now);

/* Called from avb_periodic / avb main loop on every tick. Fires
 * expired port-scoped timers. Returns true if anything fired. */
bool mrp_port_tick(avb_state_s *state, int port) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return false;
  avb_port_s *p = &state->port[port];
  int64_t now = esp_timer_get_time();
  bool fired = false;

  /* LeaveAllTimer: on fire, mark the next PDU to carry LeaveAll and
   * dispatch rLA into every Applicant/Registrar on this port.
   *
   * Wi-Fi efficiency: on a Wi-Fi AP with zero associated STAs the
   * burst goes nowhere — roll the timer forward but skip dispatch. */
  if (p->mrp_leaveall_timer_us != 0 && now >= p->mrp_leaveall_timer_us) {
    bool suppress = false;
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
    if (p->medium == avb_port_medium_wifi_ftm &&
        p->wifi_mode == avb_port_wifi_mode_ap &&
        avb_bridge_wifi_ap_sta_count() == 0) {
      suppress = true;
    }
#endif
    /* AVB Lite: no LeaveAll goes out, a peer has no shared link to
     * redeclare on. Each endpoint instead sends all its declarations
     * again, twice and JoinTime apart, as an MRP participant does after
     * a LeaveAll (profiles/avb_lite.md §6, Declaration timing). */
    if (!suppress && state->avb_lite) {
      mrp_lite_redeclare_all(port, now);
    } else if (!suppress) {
      p->mrp_leaveall_tx_pending = true;
      if (p->medium == avb_port_medium_wifi_ftm &&
          p->wifi_mode == avb_port_wifi_mode_sta)
        mrp_station_self_leaveall(port);
    }
    p->mrp_leaveall_timer_us = mrp_leaveall_next_expiry_us(p, state->avb_lite);
    fired = true;
    /* TODO: on wired and access point ports, also step this port's own
     * Registrars with mrp_event_r_la (only stations do, see
     * mrp_station_self_leaveall). */
  }

  /* PeriodicTimer: every 1 s, drive periodic! into active Applicants
   * to bump them out of Quiet states. Without this, Applicants land
   * in QA on first JoinTimer and stay there silent until the next
   * LeaveAll cycle (~10 s). On a Wi-Fi egress the listener-side
   * Registrar's LeaveTimer (~1 s) expires well before then, so the
   * listener loses sight of the talker and its decl flaps between
   * Ready and AskingFailed — which the bridge MAP merger then
   * propagates backward as a flapping listener decl. */
  /* AVB Lite does not use PeriodicTime. */
  if (p->mrp_periodic_timer_us != 0 && now >= p->mrp_periodic_timer_us &&
      state->avb_lite) {
    p->mrp_periodic_timer_us = now + MRP_PERIODIC_TIMER_US;
  }
  if (p->mrp_periodic_timer_us != 0 && now >= p->mrp_periodic_timer_us) {
    p->mrp_periodic_timer_us = now + MRP_PERIODIC_TIMER_US;
    fired = true;
    mrp_port_dispatch_periodic(port);
    /* Periodic transitions QA/QO/QP → AA/AO/AP. The Applicant SM
     * sets pending_tx on the next tx_ev (JoinTimer expiry), so we
     * arm the JoinTimer here unconditionally — tx_flush_port is a
     * cheap no-op for Applicants that don't end up with pending_tx.
     * The shared JoinTimer fires across all attribute tables on
     * the port, so one arm covers them all. */
    if (p->mrp_join_timer_us == 0) {
      p->mrp_join_timer_us = mrp_join_next_expiry_us();
    }
  }

  if (mrp_talker_release_held(state, port, now))
    fired = true;

  /* JoinTimer: armed when a state-change leaves an Applicant with a
   * non-none pending_tx. When fires, build + transmit a single MRPDU
   * per attribute on this port collecting all pending events. */
  if (p->mrp_join_timer_us != 0 && now >= p->mrp_join_timer_us) {
    p->mrp_join_timer_us = 0; /* disarm; rearm when next state change */
    fired = true;
    mrp_tx_flush_port(state, port);
  }

  /* AVB Lite: MSRP talker and listener declarations go out on their
   * own per-entry schedule as CVU SRP messages. */
  if (state->avb_lite && mrp_lite_flush(state, port, now)) {
    fired = true;
  }

  /* LeaveTimer dispatch — implementation below in §7 (after the
   * MSRP / MVRP tables are declared). Without this, a peer that
   * goes silent without rLv (yanked cable, crashed talker) holds
   * its IN-state Registrar forever and keeps admission allocated. */
  if (mrp_port_dispatch_leave_timers(state, port, now)) {
    fired = true;
  }

  return fired;
}

/* Arm the JoinTimer on `port` if not already armed. Called whenever
 * a per-attribute SM transitions to a state with pending TX. */
void mrp_port_arm_join_timer(avb_state_s *state, int port) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return;
  avb_port_s *p = &state->port[port];
  if (p->mrp_join_timer_us == 0) {
    p->mrp_join_timer_us = mrp_join_next_expiry_us();
  }
}

/* §6 — MSRP application. Origination via mrp_declare_* drives
 * per-attribute Applicants in the typed tables below; RX flows
 * through mrp_rx_msrp and dispatches into on_*_registrar_change
 * callbacks in §6a. */

/* Per-port attribute tables, linear-scan find/insert. */
#define MSRP_TALKER_TABLE_SIZE CONFIG_ESP_AVB_MSRP_TALKER_TABLE_SIZE
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
#define MSRP_LISTENER_TABLE_SIZE                                               \
  (AVB_MAX_NUM_LISTENERS + AVB_MAX_NUM_INPUT_STREAMS)
#else
#define MSRP_LISTENER_TABLE_SIZE 32
#endif
#define MSRP_DOMAIN_TABLE_SIZE 2 /* Class A and Class B */

typedef struct {
  bool valid;
  /* attr_type discriminates TALKER_ADVERTISE vs TALKER_FAILED.
   * wire.header.attr_type holds the same value; replicated here for
   * clarity. */
  msrp_attr_type_t attr_type;
  msrp_talker_message_u wire;
  mrp_sm_state_t sm;
  /* MAP-side state, used on the bridge's ingress port only: the
   * wire->priority value we last propagated to other bridged ports.
   * 0 = never propagated; 2 = Class B; 3 = Class A. Lets the MAP code
   * detect a class change mid-life (Registrar stays IN but wire
   * content shifts) and trigger a withdraw + re-declare on egress
   * instead of leaving the egress Applicant stuck on the old class. */
  uint8_t last_propagated_priority;
  /* TSpec snapshot at last propagation. Same purpose as
   * last_propagated_priority but for stream-format / bps changes
   * (SET_STREAM_FORMAT mid-life, e.g. 8ch→16ch or 48k→96k). Zero
   * before first propagation; rewritten alongside the priority on
   * every admit-declare. */
  uint16_t last_propagated_mfs;
  uint16_t last_propagated_mfi;
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
  uint32_t admitted_bps[CONFIG_ESP_AVB_NUM_PORTS];
  avb_sr_class_e admitted_class[CONFIG_ESP_AVB_NUM_PORTS];
#endif
  /* Mid-life value change quarantine: after an Lv for the old value,
   * hold off re-declaring the new one until the network has dropped
   * the old attribute. Re-declaring the same StreamID with a new TSpec
   * while a registrar still holds the old one leaves SRP switches with
   * a limbo reservation, they stop propagating the stream's advertise
   * entirely until a LeaveAll cycles it out (minutes).
   * redeclare_after_us is the latest the quarantine can last, 0 = no
   * quarantine; holdoff_leaveall_base is the port's Talker LeaveAll
   * count at the withdrawal, withdrawn_us its time. */
  int64_t redeclare_after_us;
  uint32_t holdoff_leaveall_base;
  int64_t withdrawn_us;
  /* A declaration came during the quarantine and is made at its end
   * (mrp_talker_release_held); a withdrawal cancels it. */
  bool declare_held;
  /* CVU idle-timeout stamp (avb_lite.md §6, Declaration timing):
   * refreshed on every RX of this attribute; with LeaveAll disabled
   * in AVB Lite this is the only staleness mechanism. */
  int64_t last_refresh_us;
  /* AVB Lite: earliest time this entry's Applicant may send again,
   * keeping each pair of sends JoinTime apart. */
  int64_t lite_next_tx_us;
  /* Source MAC of the peer that declared this attribute (zero for
   * locally-originated entries). AVB Lite listeners unicast their
   * CVU listener declarations to this address (avb_lite.md §6
   * item 2) instead of broadcasting. */
  eth_addr_t src_mac;
  /* True once a local declare path has owned this entry's value.
   * Guards the RX path from overwriting the declared value with a
   * peer's declaration of the same stream_id (MOTU 8D observed
   * reflecting our own Talker Advertise back with rewritten latency
   * and DA). Deliberately NOT derived from the applicant state: the
   * mid-life quarantine parks the applicant in an observer state,
   * and a reflection landing in that window would re-clobber the
   * value and self-sustain the withdraw loop. */
  bool locally_originated;
  /* TALKER_FAILED entries: the code already reported. A failure
   * re-registers every LeaveAll period, so it is logged once per code
   * until the stream advertises again. */
  bool failure_logged;
  uint8_t logged_failure_code;
} msrp_talker_entry_t;

typedef struct {
  bool valid;
  msrp_listener_message_s wire;
  msrp_listener_event_t decl_event; /* asking_failed / ready / ready_failed */
  /* Peer's most recent declaration on this port, populated by
   * msrp_rx_listener_attr. Distinct from decl_event (which records
   * what WE declare on egress) so a bridge can read each port's
   * peer-side decl independently when computing the §35.2.4.4.3
   * merged value for the talker-facing port. */
  msrp_listener_event_t peer_decl;
  /* Source MAC of the most recent declaration on this port. The MSRP
   * Listener attribute itself carries only a StreamID (8 octets on the
   * wire), so the declarer's identity has to come from the MRPDU's
   * source address. Needed to resolve which Wi-Fi STA wants a stream
   * when re-addressing group streams for the Wi-Fi hop. */
  eth_addr_t peer_mac;
  mrp_sm_state_t sm;
  int64_t last_refresh_us; /* see msrp_talker_entry_t */
  int64_t lite_next_tx_us; /* see msrp_talker_entry_t */
} msrp_listener_entry_t;

typedef struct {
  bool valid;
  msrp_domain_message_s wire;
  mrp_sm_state_t sm;
} msrp_domain_entry_t;

static msrp_talker_entry_t s_msrp_talkers[CONFIG_ESP_AVB_NUM_PORTS]
                                         [MSRP_TALKER_TABLE_SIZE];
static msrp_listener_entry_t s_msrp_listeners[CONFIG_ESP_AVB_NUM_PORTS]
                                             [MSRP_LISTENER_TABLE_SIZE];
static msrp_domain_entry_t s_msrp_domains[CONFIG_ESP_AVB_NUM_PORTS]
                                         [MSRP_DOMAIN_TABLE_SIZE];

/* Talker Advertise LeaveAlls heard from the peer on each port, and when
 * the last one came. A changed Talker Advertise waits for two of them
 * (see MSRP_VALUE_CHANGE_LEAVEALLS). */
static uint32_t s_talker_leaveall_count[CONFIG_ESP_AVB_NUM_PORTS];
static int64_t s_talker_leaveall_us[CONFIG_ESP_AVB_NUM_PORTS];

static bool stream_id_eq(const unique_id_t *a, const unique_id_t *b) {
  return memcmp(a, b, sizeof(unique_id_t)) == 0;
}

/* Talker entries are keyed by (stream_id, attr_type) — TALKER_ADVERTISE
 * and TALKER_FAILED for the same stream are distinct MRP attributes
 * with independent Applicant/Registrar pairs per §10.2. */
static msrp_talker_entry_t *msrp_talker_find(int port,
                                             const unique_id_t *stream_id,
                                             msrp_attr_type_t attr_type) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return NULL;
  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
    msrp_talker_entry_t *e = &s_msrp_talkers[port][i];
    if (e->valid && e->attr_type == attr_type &&
        stream_id_eq((const unique_id_t *)&e->wire.talker.info.stream_id,
                     stream_id)) {
      return e;
    }
  }
  return NULL;
}

/* An attribute neither registered nor declared holds no state, so its
 * entry can take a new attribute when the table is full. */
static bool mrp_sm_idle(const mrp_sm_state_t *sm) {
  return sm->registrar == mrp_registrar_mt &&
         sm->applicant == mrp_applicant_vo && sm->pending_tx == mrp_tx_none;
}

/* A full table drops the declaration, so say so, at most every 10 s. */
static void msrp_table_full_warn(const char *table, int port) {
  static int64_t last_us;
  int64_t now_us = esp_timer_get_time();
  if (last_us != 0 && now_us - last_us < 10000000)
    return;
  last_us = now_us;
  avbwarn("MSRP: %s table full on port %d, declaration dropped", table, port);
}

/* Registrar transition direction for application/MAP dispatch.
 *
 * §10.7.8 distinguishes IN (registered), LV (peer leave pending,
 * LeaveTimer running) and MT (empty). For MAP propagation the only
 * question is whether the peer's registration is alive *right now*,
 * so IN is "registered" and {LV, MT} are both "not registered." A
 * peer Lv (rLv) that takes the Registrar IN→LV must propagate as a
 * withdraw immediately — waiting for the LeaveTimer to drain to MT
 * would stall downstream tear-down by up to 1 s. */
typedef enum {
  mrp_reg_transition_none = 0,
  mrp_reg_transition_register,   /* not-IN → IN */
  mrp_reg_transition_deregister, /* IN → not-IN */
} mrp_reg_transition_e;

static void mrp_on_talker_registrar_change(avb_state_s *state, int port,
                                           msrp_attr_type_t attr_type,
                                           const msrp_talker_message_u *wire,
                                           mrp_reg_transition_e tr,
                                           eth_addr_t *src_addr);

/* True when one of this entity's inputs listens to the stream. */
static bool msrp_stream_bound(const avb_state_s *state,
                              const unique_id_t *stream_id) {
  static const uint8_t none[UNIQUE_ID_LEN] = {0};
  if (state == NULL || memcmp(stream_id, none, UNIQUE_ID_LEN) == 0)
    return false;
  for (size_t i = 0;
       i < state->num_input_streams && i < AVB_MAX_NUM_INPUT_STREAMS; i++) {
    if (memcmp(state->input_streams[i].stream_id, stream_id, UNIQUE_ID_LEN) ==
        0)
      return true;
  }
  return false;
}

static msrp_talker_entry_t *msrp_talker_claim(msrp_talker_entry_t *slot,
                                              const unique_id_t *stream_id,
                                              msrp_attr_type_t attr_type) {
  memset(slot, 0, sizeof(*slot));
  slot->valid = true;
  slot->attr_type = attr_type;
  memcpy(&slot->wire.talker.info.stream_id, stream_id, sizeof(unique_id_t));
  slot->sm.applicant = mrp_applicant_vo;
  slot->sm.registrar = mrp_registrar_mt;
  slot->sm.pending_tx = mrp_tx_none;
  return slot;
}

static msrp_talker_entry_t *
msrp_talker_find_or_insert(avb_state_s *state, int port,
                           const unique_id_t *stream_id,
                           msrp_attr_type_t attr_type) {
  msrp_talker_entry_t *e = msrp_talker_find(port, stream_id, attr_type);
  if (e != NULL)
    return e;
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return NULL;
  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
    msrp_talker_entry_t *slot = &s_msrp_talkers[port][i];
    if (!slot->valid)
      return msrp_talker_claim(slot, stream_id, attr_type);
  }
  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
    msrp_talker_entry_t *slot = &s_msrp_talkers[port][i];
    /* A declaration held off after a value change looks idle (its
     * Applicant waits in VO) but still owns the stream; giving its slot
     * away lost the hold-off and, with the table full, the declaration. */
    if (mrp_sm_idle(&slot->sm) && slot->redeclare_after_us == 0 &&
        !msrp_stream_bound(state,
                           (const unique_id_t *)&slot->wire.talker.info
                               .stream_id))
      return msrp_talker_claim(slot, stream_id, attr_type);
  }
  /* Full: a bound stream takes an unbound peer entry, unregistered first. */
  if (msrp_stream_bound(state, stream_id)) {
    msrp_talker_entry_t *victim = NULL;
    for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
      msrp_talker_entry_t *slot = &s_msrp_talkers[port][i];
      if (slot->locally_originated || slot->declare_held ||
          slot->redeclare_after_us != 0 ||
          slot->sm.applicant != mrp_applicant_vo ||
          msrp_stream_bound(state, (const unique_id_t *)&slot->wire.talker
                                       .info.stream_id))
        continue;
      if (victim == NULL || (victim->sm.registrar == mrp_registrar_in &&
                             slot->sm.registrar != mrp_registrar_in))
        victim = slot;
    }
    if (victim != NULL) {
      const uint8_t *sid = (const uint8_t *)stream_id;
      avbwarn("MSRP: talker table full on port %d, an unbound stream's entry "
              "goes to input stream %02x%02x%02x%02x%02x%02x%02x%02x",
              port, sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6],
              sid[7]);
      if (victim->sm.registrar != mrp_registrar_mt)
        mrp_on_talker_registrar_change(state, port, victim->attr_type,
                                       &victim->wire,
                                       mrp_reg_transition_deregister, NULL);
      return msrp_talker_claim(victim, stream_id, attr_type);
    }
  }
  msrp_table_full_warn("talker", port);
  return NULL; /* table full */
}

/* Public query: is the TALKER_ADVERTISE Registrar currently IN for
 * this (port, stream_id)? Used by the listener-side decl_event
 * helper so its decision is based on actual SM state, not on a
 * transition-only cached flag (which misses already-IN bind events). */
bool mrp_talker_advertise_active(int port, const unique_id_t *stream_id) {
  msrp_talker_entry_t *e =
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_advertise);
  /* LV counts as registered: per 802.1Q the Registrar deregisters only
   * when the LeaveTimer expires into MT. Treating leave-pending as
   * gone made the listener declaration flap AskingFailed for the
   * LeaveTimer window after every peer LeaveAll cycle. */
  return e != NULL && (e->sm.registrar == mrp_registrar_in ||
                       e->sm.registrar == mrp_registrar_lv);
}

bool mrp_talker_advertise_tspec(int port, const unique_id_t *stream_id,
                                uint16_t *max_frame_size,
                                uint16_t *max_interval_frames) {
  if (!mrp_talker_advertise_active(port, stream_id))
    return false;
  msrp_talker_entry_t *e =
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_advertise);
  *max_frame_size =
      (uint16_t)octets_to_uint(e->wire.talker.info.tspec_max_frame_size, 2);
  *max_interval_frames =
      (uint16_t)octets_to_uint(e->wire.talker.info.tspec_max_frame_interval, 2);
  return true;
}

/* True while a talker declaration of ours is withdrawn and held off
 * after a value change (see MSRP_VALUE_CHANGE_HOLDOFF_US). The stream has
 * no Talker Advertise on the wire then and must not be transmitted. */
bool mrp_talker_advertise_held_off(int port, const unique_id_t *stream_id) {
  msrp_talker_entry_t *e =
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_advertise);
  return e != NULL && e->redeclare_after_us != 0;
}

bool mrp_talker_failed_active(int port, const unique_id_t *stream_id,
                              uint8_t *failure_code_out) {
  msrp_talker_entry_t *e =
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_failed);
  /* AVB Lite has no LeaveAll, so LV only follows the talker's Lv, which
   * ends the refusal's precedence at once (profiles/avb_lite.md §6
   * item 10). */
  if (e == NULL || (e->sm.registrar != mrp_registrar_in &&
                    (s_mrp_lite || e->sm.registrar != mrp_registrar_lv))) {
    return false;
  }
  if (failure_code_out) {
    *failure_code_out = e->wire.talker_failed.failure_code;
  }
  return true;
}

static msrp_listener_entry_t *msrp_listener_find(int port,
                                                 const unique_id_t *stream_id) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return NULL;
  for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE; i++) {
    msrp_listener_entry_t *e = &s_msrp_listeners[port][i];
    if (e->valid &&
        stream_id_eq((const unique_id_t *)&e->wire.stream_id, stream_id)) {
      return e;
    }
  }
  return NULL;
}

static msrp_listener_entry_t *
msrp_listener_find_or_insert(int port, const unique_id_t *stream_id) {
  msrp_listener_entry_t *e = msrp_listener_find(port, stream_id);
  if (e != NULL)
    return e;
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return NULL;
  for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE; i++) {
    msrp_listener_entry_t *slot = &s_msrp_listeners[port][i];
    if (!slot->valid) {
      memset(slot, 0, sizeof(*slot));
      slot->valid = true;
      memcpy(&slot->wire.stream_id, stream_id, sizeof(unique_id_t));
      slot->sm.applicant = mrp_applicant_vo;
      slot->sm.registrar = mrp_registrar_mt;
      slot->sm.pending_tx = mrp_tx_none;
      return slot;
    }
  }
  for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE; i++) {
    msrp_listener_entry_t *slot = &s_msrp_listeners[port][i];
    if (mrp_sm_idle(&slot->sm)) {
      memset(slot, 0, sizeof(*slot));
      slot->valid = true;
      memcpy(&slot->wire.stream_id, stream_id, sizeof(unique_id_t));
      slot->sm.applicant = mrp_applicant_vo;
      slot->sm.registrar = mrp_registrar_mt;
      slot->sm.pending_tx = mrp_tx_none;
      return slot;
    }
  }
  msrp_table_full_warn("listener", port);
  return NULL;
}

static msrp_domain_entry_t *msrp_domain_find_or_insert(int port,
                                                       uint8_t sr_class_id) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return NULL;
  for (int i = 0; i < MSRP_DOMAIN_TABLE_SIZE; i++) {
    msrp_domain_entry_t *e = &s_msrp_domains[port][i];
    if (e->valid && e->wire.sr_class_id == sr_class_id)
      return e;
  }
  for (int i = 0; i < MSRP_DOMAIN_TABLE_SIZE; i++) {
    msrp_domain_entry_t *slot = &s_msrp_domains[port][i];
    if (!slot->valid) {
      memset(slot, 0, sizeof(*slot));
      slot->valid = true;
      slot->wire.sr_class_id = sr_class_id;
      slot->sm.applicant = mrp_applicant_vo;
      slot->sm.registrar = mrp_registrar_mt;
      slot->sm.pending_tx = mrp_tx_none;
      return slot;
    }
  }
  return NULL;
}

/* ----- §6a  SM-driven RX entry point -----
 *
 * Walks an MSRP message buffer, dispatches peer events into the
 * matching per-attribute SMs and fires the on_*_registrar_change
 * application callbacks below for both endpoint bookkeeping and
 * bridge MAP propagation. */

static inline mrp_reg_transition_e
mrp_reg_transition(mrp_registrar_state_e before, mrp_registrar_state_e after) {
  bool was_in = (before == mrp_registrar_in);
  bool is_in = (after == mrp_registrar_in);
  if (!was_in && is_in)
    return mrp_reg_transition_register;
  if (was_in && !is_in)
    return mrp_reg_transition_deregister;
  return mrp_reg_transition_none;
}

/* Application transition callbacks fire on every MSRP RX. The `tr`
 * argument distinguishes Registrar register/deregister EDGES (which
 * drive MAP propagation + admission accounting once per edge) from
 * in-registration updates (endpoint bookkeeping — talker DB,
 * accumulated_latency propagation, listener readiness — that can
 * run per RX). */

#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
/* Forward decls — definitions live in §6b (below) but the callbacks
 * are in §6a (above §6b). */
extern int avb_srp_admission_try_admit(int port_index, avb_sr_class_e cls,
                                       uint32_t request_bps);
extern void avb_srp_admission_release(int port_index, avb_sr_class_e cls,
                                      uint32_t request_bps);
extern uint32_t avb_srp_admission_link_rate_bps(int port_index);

/* Class A goes toward the Wi-Fi port only where the access point
 * delivers at least 12000 frames a second, one Class A stream with a
 * quarter left to best effort, and only with the opt-in set. */
static bool msrp_wifi_class_a_allowed(const avb_state_s *state) {
#ifdef CONFIG_ESP_AVB_WIFI_DELIVERABLE_FRAMES
  return state->config.allow_class_a_over_wifi &&
         CONFIG_ESP_AVB_WIFI_DELIVERABLE_FRAMES >= 12000;
#else
  (void)state;
  return false;
#endif
}
/* Streams whose Class A refusal toward Wi-Fi is logged: a talker that
 * registers again, as some do every LeaveAll cycle, is not logged again
 * until its stream is decided otherwise. */
#define MSRP_CLASS_A_LOGGED_SIZE 8
static unique_id_t s_class_a_logged[MSRP_CLASS_A_LOGGED_SIZE];
static int s_class_a_logged_next;

static bool msrp_class_a_refusal_logged(const unique_id_t *stream_id) {
  for (int i = 0; i < MSRP_CLASS_A_LOGGED_SIZE; i++) {
    if (memcmp(s_class_a_logged[i], stream_id, UNIQUE_ID_LEN) == 0)
      return true;
  }
  memcpy(s_class_a_logged[s_class_a_logged_next], stream_id, UNIQUE_ID_LEN);
  s_class_a_logged_next =
      (s_class_a_logged_next + 1) % MSRP_CLASS_A_LOGGED_SIZE;
  return false;
}

static void msrp_class_a_refusal_forget(const unique_id_t *stream_id) {
  for (int i = 0; i < MSRP_CLASS_A_LOGGED_SIZE; i++) {
    if (memcmp(s_class_a_logged[i], stream_id, UNIQUE_ID_LEN) == 0)
      memset(s_class_a_logged[i], 0, UNIQUE_ID_LEN);
  }
}
#ifdef CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS
static bool msrp_wifi_admission_refused(const unique_id_t *stream_id);
/* The Wi-Fi port admission runs on, -1 before its first update. */
static int s_wifi_admission_port = -1;
#endif

static void msrp_release_admission(msrp_talker_entry_t *entry, int port) {
  if (!entry || !entry->admitted_bps[port])
    return;
  avb_srp_admission_release(port, entry->admitted_class[port],
                            entry->admitted_bps[port]);
  entry->admitted_bps[port] = 0;
}

static int msrp_update_admission(msrp_talker_entry_t *entry, int port,
                                 avb_sr_class_e cls, uint32_t bps) {
  if (!entry)
    return -1;
  if (entry->admitted_bps[port] == bps && bps != 0 &&
      entry->admitted_class[port] == cls)
    return 0;
  msrp_release_admission(entry, port);
  int result = avb_srp_admission_try_admit(port, cls, bps);
  if (result == 0) {
    entry->admitted_bps[port] = bps;
    entry->admitted_class[port] = cls;
  }
  return result;
}
#endif
/* Same forward-decl rationale — used by the domain callback. */
static uint16_t avb_msrp_mapping_index_for_class_id(uint8_t class_id);

/* ----- Listener-side connection-tracking helpers used by the
 * listener callback. Operate on the talker-side output_streams[]
 * table; a peer listener's MSRP declarations drive msrp_ready /
 * asking_failed flags on the per-stream connected_listeners[] list. */

static int find_connected_listener(avb_talker_stream_s *stream,
                                   eth_addr_t *mac_addr) {
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  for (int i = 0; i < count && i < AVB_MAX_NUM_CONNECTED_LISTENERS; i++) {
    if (memcmp(stream->connected_listeners[i].mac_addr, mac_addr,
               ETH_ADDR_LEN) == 0) {
      return i;
    }
  }
  return -1;
}

static int find_connected_listener_by_entity(avb_talker_stream_s *stream,
                                             const unique_id_t entity_id) {
  static const unique_id_t zero_id = {0};
  if (memcmp(entity_id, zero_id, UNIQUE_ID_LEN) == 0)
    return -1;
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  for (int i = 0; i < count && i < AVB_MAX_NUM_CONNECTED_LISTENERS; i++) {
    if (memcmp(stream->connected_listeners[i].identity.id, entity_id,
               UNIQUE_ID_LEN) == 0) {
      return i;
    }
  }
  return -1;
}

static int add_connected_listener(avb_talker_stream_s *stream,
                                  eth_addr_t *mac_addr) {
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  if (count >= AVB_MAX_NUM_CONNECTED_LISTENERS)
    return -1;
  memcpy(stream->connected_listeners[count].mac_addr, mac_addr, ETH_ADDR_LEN);
  count++;
  int_to_octets(&count, stream->connection_count, 2);
  return count - 1;
}

/* Resolve/merge an MSRP listener declaration (known by source MAC) with any
 * existing ACMP CONNECT_TX state (known by listener entity_id/uid). Streaming
 * is allowed only when both halves are present: MSRP Ready + ACMP connected. */
static int find_or_add_msrp_listener(avb_state_s *state,
                                     avb_talker_stream_s *stream,
                                     eth_addr_t *mac_addr) {
  int idx = find_connected_listener(stream, mac_addr);
  if (idx >= 0)
    return idx;

  /* One host can advertise several listener entities from one MAC: merge
   * into the ACMP row of any of them, and name a new row only when the MAC
   * belongs to a single listener entity. */
  int entities_at_mac = 0;
  int sole_listener_idx = NOT_FOUND;
#ifdef CONFIG_ESP_AVB_ATDECC /* bridge has no local ATDECC entity table */
  for (size_t i = 0; i < state->num_listeners; i++) {
    if (memcmp(state->listeners[i].mac_addr, mac_addr, ETH_ADDR_LEN) != 0)
      continue;
    idx = find_connected_listener_by_entity(stream,
                                            state->listeners[i].entity_id);
    if (idx >= 0) {
      memcpy(stream->connected_listeners[idx].mac_addr, mac_addr, ETH_ADDR_LEN);
      return idx;
    }
    entities_at_mac++;
    sole_listener_idx = (int)i;
  }
#endif

  idx = add_connected_listener(stream, mac_addr);
  if (idx >= 0 && entities_at_mac == 1) {
    memcpy(stream->connected_listeners[idx].identity.id,
           state->listeners[sole_listener_idx].entity_id, UNIQUE_ID_LEN);
    memset(stream->connected_listeners[idx].identity.uid, 0, 2);
  }
  return idx;
}

/* §35.2.2.8.6 helper — bridge's own forwarding-latency contribution
 * for one egress port, in nanoseconds. Aggregated onto the inbound
 * accumulated_latency at MAP propagation time. Estimate is worst-
 * case full-MFS serialization at link rate plus a small bridge
 * processing constant; refine when we have real per-egress queue
 * measurements. Wi-Fi gets a much larger constant — variance is
 * dominated by CSMA backoff and beacon-driven scheduling rather
 * than nominal link rate. */
static uint32_t avb_port_forwarding_latency_ns(const avb_port_s *p) {
  const uint32_t bridge_proc_ns = 30000u; /* ~30 µs SoC proc + queue */
  if (p->medium == avb_port_medium_wifi_ftm) {
    return 500000u + bridge_proc_ns; /* ~500 µs Wi-Fi worst case */
  }
  uint32_t link_mbps = p->link_speed_mbps ? p->link_speed_mbps : 100u;
  /* Serialization time = bits / link_rate. 1500 B = 12000 bits.
   * 12000 ns/Mbps × 1000 = 12,000,000 / link_mbps ns per MFS. */
  uint32_t ser_ns = 12000000u / link_mbps;
  return ser_ns + bridge_proc_ns;
}

/* Patch the just-declared egress entry's accumulated_latency to the
 * aggregated value (inbound + bridge contribution). Done AFTER
 * mrp_declare_*_advertise / _failed because mrp_build_talker_info
 * always rebuilds the field from a port-local default; the bridge
 * propagation needs to override with the cumulative path latency
 * per §35.2.2.8.6. */
static void mrp_patch_egress_accumulated_latency(int port,
                                                 const unique_id_t *stream_id,
                                                 msrp_attr_type_t attr_type,
                                                 uint32_t total_ns) {
  msrp_talker_entry_t *eg = msrp_talker_find(port, stream_id, attr_type);
  if (eg == NULL)
    return;
  uint8_t *field = (attr_type == msrp_attr_type_talker_failed)
                       ? eg->wire.talker_failed.info.accumulated_latency
                       : eg->wire.talker.info.accumulated_latency;
  int_to_octets(&total_ns, field, 4);
}

/* A talker's own Talker Advertise starts accumulated_latency at its
 * egress port's contribution (IEEE 802.1Q-2022 35.2.2.8.6); across a
 * Wi-Fi hop that is the hop's estimate, which the access point does not
 * add to an uplink stream. */
void mrp_set_talker_latency(avb_state_s *state, int port,
                            const unique_id_t *stream_id) {
  uint32_t latency_ns =
      state->port[port].medium == avb_port_medium_wifi_ftm
          ? avb_port_forwarding_latency_ns(&state->port[port])
          : 15000u;
  mrp_patch_egress_accumulated_latency(
      port, stream_id, msrp_attr_type_talker_advertise, latency_ns);
}

static bool any_listener_ready(avb_talker_stream_s *stream) {
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  for (int i = 0; i < count && i < AVB_MAX_NUM_CONNECTED_LISTENERS; i++) {
    if (stream->connected_listeners[i].msrp_ready) {
      return true;
    }
  }
  return false;
}

static bool any_listener_acmp_connected(avb_talker_stream_s *stream) {
  uint16_t count = octets_to_uint(stream->connection_count, 2);
  for (int i = 0; i < count && i < AVB_MAX_NUM_CONNECTED_LISTENERS; i++) {
    if (stream->connected_listeners[i].acmp_connected) {
      return true;
    }
  }
  return false;
}

static void mrp_on_talker_registrar_change(avb_state_s *state, int port,
                                           msrp_attr_type_t attr_type,
                                           const msrp_talker_message_u *wire,
                                           mrp_reg_transition_e tr,
                                           eth_addr_t *src_addr) {
  (void)src_addr;

  const talker_adv_info_s *info = &wire->talker.info;

  /* ----- Endpoint-side bookkeeping — runs every RX -----
   * Updates the per-input_stream MSRP state (accumulated_latency,
   * talker_advertised flag, failure code) used by
   * avb_input_stream_decl_event to drive our outgoing listener
   * declarations per Milan §5.5. */
  /* Mirror the §35.2.2.8.4 failure_code into our input_stream slot
   * for ATDECC stream_info responses. decl_event derivation in
   * avb_input_stream_decl_event queries the MRP SM directly, so it
   * doesn't depend on this mirror — but the AECP GET_STREAM_INFO
   * path expects a stored value. */
  bool is_failed_attr = (attr_type == msrp_attr_type_talker_failed);
  static const uint8_t zero_stream_id[UNIQUE_ID_LEN] = {0};
  if (memcmp(info->stream_id, zero_stream_id, UNIQUE_ID_LEN) != 0) {
    for (int i = 0; i < AVB_MAX_NUM_INPUT_STREAMS; i++) {
      if (memcmp(state->input_streams[i].stream_id, info->stream_id,
                 UNIQUE_ID_LEN) == 0) {
        /* msrp_accumulated_latency and msrp_failure_code reflect the
         * wire's CURRENT content and must be refreshed on every RX,
         * not only on Registrar transition edges — otherwise an ACMP
         * CONNECT that binds input_streams[i].stream_id AFTER the
         * peer's first TALKER_FAILED arrival would miss the register
         * edge and never record the failure code (steady-state
         * subsequent RX is tr=none and would not fire the edge). */
        memcpy(state->input_streams[i].msrp_accumulated_latency,
               info->accumulated_latency, 4);
        if (is_failed_attr) {
          state->input_streams[i].msrp_failure_code[0] =
              wire->talker_failed.failure_code;
          state->input_streams[i].msrp_failure_code[1] = 0;
        } else if (!state->avb_lite ||
                   !mrp_talker_failed_active(port,
                                             (const unique_id_t *)info->stream_id,
                                             NULL)) {
          /* Fresh TALKER_ADVERTISE supersedes any stale failure, except
           * an AVB Lite unicast refusal still in force. */
          state->input_streams[i].msrp_failure_code[0] = 0;
          state->input_streams[i].msrp_failure_code[1] = 0;
        }
        /* Talker left a previously-failed registration: wipe the
         * code so AECP doesn't keep reporting a stale failure after
         * the talker is gone. */
        if (tr == mrp_reg_transition_deregister && is_failed_attr) {
          state->input_streams[i].msrp_failure_code[0] = 0;
          state->input_streams[i].msrp_failure_code[1] = 0;
        }
#if !defined(CONFIG_ESP_AVB_ROLE_BRIDGE)
        /* The listener declaration follows the talker's registration
         * now, not at its next periodic redeclaration up to 1 s on. */
        if (tr != mrp_reg_transition_none && state->input_streams[i].connected)
          mrp_declare_listener(state, port, &state->input_streams[i].stream_id,
                               avb_listener_decl_event(state, (uint16_t)i));
#endif
        break;
      }
    }
  }

#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
  /* ----- Bridge MAP propagation -----
   *
   * Fires on Registrar transition edges (the common case: peer just
   * registered or deregistered the attribute), AND on mid-life
   * class-change events — when the Registrar stays IN but the
   * wire's priority field shifts (e.g., a controller re-bound the
   * talker stream from Class A to Class B via ACMP CONNECT_TX). The
   * SM doesn't transition on a content change, so without the
   * class-update path the egress Applicant would stay stuck on the
   * old class indefinitely. */
  if (state->port[port].type != avb_port_type_bridged)
    return;

  /* §35.2.2.8.6 accumulated_latency must aggregate the bridge's own
   * forwarding contribution onto the inbound value as we propagate
   * port→port. Inbound value lives in the wire info we just RX'd;
   * the per-port forwarding-latency estimate comes from the link
   * speed and medium (worst-case serialization for one full MFS
   * frame plus a queueing/processing constant). */
  uint32_t inbound_lat_ns =
      (uint32_t)octets_to_uint(info->accumulated_latency, 4);

  const unique_id_t *stream_id = (const unique_id_t *)&info->stream_id;
  const eth_addr_t *dest = &info->stream_dest_addr;
  const uint8_t *vlan = info->vlan_id;
  uint16_t mfs = (uint16_t)octets_to_uint(info->tspec_max_frame_size, 2);
  uint16_t mfi = (uint16_t)octets_to_uint(info->tspec_max_frame_interval, 2);
  uint8_t new_priority = info->priority;
  avb_sr_class_e new_cls =
      (new_priority == 3) ? AVB_SR_CLASS_A : AVB_SR_CLASS_B;
  uint32_t new_intervals = (new_cls == AVB_SR_CLASS_A) ? 8000u : 4000u;
  /* TSpec frames plus the 42 octets of framing MaxFrameSize leaves out
   * (IEEE 802.1Q-2022 34.4). */
  uint32_t new_bps =
      ((uint32_t)mfs + 42u) * (uint32_t)mfi * new_intervals * 8u;
  bool is_failed = (attr_type == msrp_attr_type_talker_failed);

  /* Look up the ingress-side entry so we can track and update the
   * last-propagated priority + TSpec snapshot. The entry was either
   * just inserted or already existed when msrp_rx_talker_attr
   * stepped its SM. */
  msrp_talker_entry_t *ingress = msrp_talker_find(port, stream_id, attr_type);
  uint8_t old_priority = ingress ? ingress->last_propagated_priority : 0;
  uint16_t old_mfs = ingress ? ingress->last_propagated_mfs : 0;
  uint16_t old_mfi = ingress ? ingress->last_propagated_mfi : 0;

  /* Decide the kind of MAP work needed. */
  bool do_release = false;      /* release the recorded reservation */
  bool do_withdraw = false;      /* mrp_withdraw_talker on egress */
  bool do_admit_declare = false; /* admit + declare with new class */

  if (tr == mrp_reg_transition_register) {
    do_admit_declare = true;
  } else if (tr == mrp_reg_transition_deregister) {
    do_withdraw = true;
    do_release = (old_priority != 0 && !is_failed);
  } else /* tr == none */ {
    bool priority_changed = (old_priority != 0 && old_priority != new_priority);
    bool tspec_changed =
        (old_priority != 0 && !is_failed && (old_mfs != mfs || old_mfi != mfi));
    if (priority_changed || tspec_changed) {
      /* Mid-life change — full cycle to release old admission, withdraw
       * stale advertise/failed, and re-admit at the new bps. */
      do_release = !is_failed;
      do_withdraw = true;
      do_admit_declare = true;
    } else {
      return; /* steady-state RX, nothing for MAP to do */
    }
  }

  bool propagate_class_b = (new_cls == AVB_SR_CLASS_B);

  for (int y = 0; y < CONFIG_ESP_AVB_NUM_PORTS; y++) {
    if (y == port)
      continue;
    if (state->port[y].type != avb_port_type_bridged)
      continue;

    if (do_release) {
      msrp_release_admission(ingress, y);
    }
    if (do_withdraw) {
      mrp_withdraw_talker(state, y, stream_id);
    }
    if (!do_admit_declare) {
      continue;
    }

    uint32_t egress_lat_ns =
        inbound_lat_ns + avb_port_forwarding_latency_ns(&state->port[y]);

    if (is_failed) {
      /* Pass FAILED through verbatim — admission doesn't apply, and
       * §35.2.4 cascade semantics require us to preserve the upstream
       * bridge's failure_bridge_id rather than overwrite it with our
       * own. */
      mrp_declare_talker_failed(state, y, stream_id, dest, vlan, mfs, mfi,
                                wire->talker_failed.failure_code,
                                propagate_class_b,
                                wire->talker_failed.failure_bridge_id);
      mrp_patch_egress_accumulated_latency(
          y, stream_id, msrp_attr_type_talker_failed, egress_lat_ns);
      continue;
    }

    /* Class A on Wi-Fi egress: 125 µs presentation budget cannot be
     * met by any 802.11 medium, so the stream is not admissible. Per
     * 802.1Q-2018 §35.2.4.3, declare TALKER_FAILED with
     * insufficient_bandwidth_for_traffic_class so the downstream
     * listener sees ReadyFailed and reports the problem upward
     * (a silent skip would let ACMP/MSRP report SUCCESS on a path
     * that can never carry audio).
     *
     * AVB Wireless §4 and §5.2 admit Class A toward the hop only where
     * the access point delivers at least 12000 frames a second and
     * allow_class_a_over_wifi is set; it then faces the frame budget
     * like Class B. */
    if (state->port[y].medium == avb_port_medium_wifi_ftm &&
        new_cls == AVB_SR_CLASS_A && !msrp_wifi_class_a_allowed(state)) {
      msrp_release_admission(ingress, y);
      if (!msrp_class_a_refusal_logged(stream_id)) {
        const uint8_t *sid = (const uint8_t *)stream_id;
        avbwarn("MAP: Class A stream %02x%02x%02x%02x%02x%02x%02x%02x "
                "refused toward Wi-Fi port %d, Class A not allowed there",
                sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6],
                sid[7], y);
      }
      mrp_declare_talker_failed(state, y, stream_id, dest, vlan, mfs, mfi,
                                insufficient_bandwidth_for_traffic_class,
                                propagate_class_b, NULL);
      mrp_patch_egress_accumulated_latency(
          y, stream_id, msrp_attr_type_talker_failed, egress_lat_ns);
      continue;
    }

    if (state->port[y].medium == avb_port_medium_wifi_ftm)
      msrp_class_a_refusal_forget(stream_id);

#ifdef CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS
    /* The Wi-Fi port admits when a listener station declares
     * (msrp_wifi_admission_update), so a stream no station wants takes
     * nothing from it. Until then, keep any refusal already made. */
    if (state->port[y].medium == avb_port_medium_wifi_ftm) {
      if (msrp_wifi_admission_refused(stream_id)) {
        mrp_declare_talker_failed(state, y, stream_id, dest, vlan, mfs, mfi,
                                  insufficient_bandwidth, propagate_class_b,
                                  NULL);
        mrp_patch_egress_accumulated_latency(
            y, stream_id, msrp_attr_type_talker_failed, egress_lat_ns);
      } else {
        mrp_declare_talker_advertise(state, y, stream_id, dest, vlan, mfs,
                                     mfi, propagate_class_b);
        mrp_patch_egress_accumulated_latency(
            y, stream_id, msrp_attr_type_talker_advertise, egress_lat_ns);
      }
      continue;
    }
#endif
    int adm = msrp_update_admission(ingress, y, new_cls, new_bps);
    if (adm == 0) {
      mrp_declare_talker_advertise(state, y, stream_id, dest, vlan, mfs, mfi,
                                   propagate_class_b);
      mrp_patch_egress_accumulated_latency(
          y, stream_id, msrp_attr_type_talker_advertise, egress_lat_ns);
    } else {
      avbwarn("MAP: admission reject port=%d cls=%d req=%u bps (rc=%d)", y,
              (int)new_cls, (unsigned)new_bps, adm);
      mrp_declare_talker_failed(state, y, stream_id, dest, vlan, mfs, mfi,
                                insufficient_bandwidth_for_traffic_class,
                                propagate_class_b, NULL);
      mrp_patch_egress_accumulated_latency(
          y, stream_id, msrp_attr_type_talker_failed, egress_lat_ns);
    }
  }

  /* Update the per-stream propagation snapshot so the next RX can
   * detect subsequent class / TSpec changes. */
  if (ingress) {
    if (do_admit_declare) {
      ingress->last_propagated_priority = new_priority;
      ingress->last_propagated_mfs = mfs;
      ingress->last_propagated_mfi = mfi;
    } else if (do_withdraw) {
      ingress->last_propagated_priority = 0;
      ingress->last_propagated_mfs = 0;
      ingress->last_propagated_mfi = 0;
    }
  }
#else
  (void)port;
  (void)attr_type;
  (void)tr;
#endif
}

#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
/* IEEE 802.1Q-2018 §35.2.4.4.3 — merge listener declarations from
 * every bridged port except `exclude_port` for `stream_id`. Returns
 * true and writes *out if at least one downstream listener has its
 * Registrar IN for this stream; false otherwise (caller should
 * withdraw on the egress port).
 *
 *   any Ready Failed                       -> Ready Failed
 *   any Ready + any Asking Failed          -> Ready Failed
 *   any Ready, no failed                   -> Ready
 *   only Asking Failed                     -> Asking Failed
 *
 * Only Registrar=IN entries contribute; LV/MT means the peer's
 * declaration is no longer live and must not pin the merged value. */
static bool msrp_merge_listener_decls(int exclude_port,
                                      const unique_id_t *stream_id,
                                      msrp_listener_event_t *out) {
  bool any_ready = false;
  bool any_asking = false;
  bool any_ready_failed = false;
  for (int p = 0; p < CONFIG_ESP_AVB_NUM_PORTS; p++) {
    if (p == exclude_port)
      continue;
    msrp_listener_entry_t *e = msrp_listener_find(p, stream_id);
    if (e == NULL)
      continue;
    if (e->sm.registrar != mrp_registrar_in)
      continue;
    msrp_listener_event_t decl = e->peer_decl;
#ifdef CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS
    /* The bridge refused the stream toward the Wi-Fi port, so its
     * listener stations cannot be served whatever they declare. */
    if (p == s_wifi_admission_port && decl != msrp_listener_event_ignore &&
        msrp_wifi_admission_refused(stream_id))
      decl = msrp_listener_event_asking_failed;
#endif
    switch (decl) {
    case msrp_listener_event_ready:
      any_ready = true;
      break;
    case msrp_listener_event_asking_failed:
      any_asking = true;
      break;
    case msrp_listener_event_ready_failed:
      any_ready_failed = true;
      break;
    default:
      break;
    }
  }
  if (!any_ready && !any_asking && !any_ready_failed)
    return false;
  if (any_ready_failed || (any_ready && any_asking)) {
    *out = msrp_listener_event_ready_failed;
  } else if (any_ready) {
    *out = msrp_listener_event_ready;
  } else {
    *out = msrp_listener_event_asking_failed;
  }
  return true;
}
#endif

#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
/* Re-declare a stream's merged listener declaration on every bridged
 * port other than `port`, where it changed. */
static void msrp_propagate_listener(avb_state_s *state, int port,
                                    const unique_id_t *stream_id) {
  for (int y = 0; y < CONFIG_ESP_AVB_NUM_PORTS; y++) {
    if (y == port)
      continue;
    if (state->port[y].type != avb_port_type_bridged)
      continue;

    msrp_listener_event_t merged;
    bool has_merged = msrp_merge_listener_decls(y, stream_id, &merged);
    msrp_listener_entry_t *egress = msrp_listener_find(y, stream_id);
    bool currently_declaring =
        (egress != NULL && egress->sm.applicant != mrp_applicant_vo);

    if (!has_merged) {
      if (currently_declaring) {
        mrp_withdraw_listener(state, y, stream_id);
      }
    } else {
      if (!currently_declaring || egress->decl_event != merged) {
        mrp_declare_listener(state, y, stream_id, merged);
      }
    }
  }
}
#endif

static void mrp_on_listener_registrar_change(
    avb_state_s *state, int port, const msrp_listener_message_s *wire,
    mrp_reg_transition_e tr, bool peer_decl_changed, eth_addr_t *src_addr) {
  /* §35.2.2.4.4 listener declaration nibble lives in event_decl_data[1]
   * event1 (2 bits). Values match msrp_listener_event_t (1=AskingFailed,
   * 2=Ready, 3=ReadyFailed). */
  msrp_listener_event_t decl =
      (msrp_listener_event_t)wire->event_decl_data[1].declaration.event1;
  int attr_event = 0, unused1 = 0, unused2 = 0;
  three_pe_to_int(wire->event_decl_data[0].event, &attr_event, &unused1,
                  &unused2);

  /* ----- Endpoint-side (talker-side) bookkeeping — runs every RX -----
   * If this listener declaration is for one of our output streams,
   * update the per-listener msrp_ready / asking_failed flags and
   * start/stop streaming as appropriate. ACMP DISCONNECT_TX is
   * authoritative for tearing down the listener entry itself;
   * MSRP only flips the readiness flags. */
  for (int i = 0; i < state->num_output_streams; i++) {
    avb_talker_stream_s *stream = &state->output_streams[i];
    if (memcmp(wire->stream_id, stream->stream_id, UNIQUE_ID_LEN) != 0)
      continue;
    /* MSRP alone starts and stops a Milan talker's streams, and the
     * video output's on any talker: its listeners declare Ready with no
     * ACMP. */
    bool msrp_alone = state->config.milan_compliant ||
                      avb_output_is_video(state, (uint16_t)i);

    /* Registrar aged out — LeaveTimer expiry after a LeaveAll with no
     * re-declaration and no wire Lv (the peer vanished silently). On
     * this path src_addr is NULL and the stored wire event is the
     * stale last Join, so it must be handled before the event-based
     * branches below. Registrar MT means nobody on this port declares
     * Listener for this stream anymore: clear readiness on every row
     * and purge rows that never completed ACMP, so connection_count
     * tracks live listeners again. */
    if (src_addr == NULL) {
      /* AVB Lite: every listener's declarations go unicast to this
       * talker and refresh only every 10 to 15 s, so one listener's Lv
       * lets the shared registration expire while the others still
       * want the stream. Rows age out one by one on their own refresh
       * stamps (avb_lite_update_stream_tx_addrs) instead. */
      if (tr == mrp_reg_transition_deregister && !state->avb_lite) {
        int count = octets_to_uint(stream->connection_count, 2);
        if (count > AVB_MAX_NUM_CONNECTED_LISTENERS)
          count = AVB_MAX_NUM_CONNECTED_LISTENERS;
        for (int lidx = count - 1; lidx >= 0; lidx--) {
          stream->connected_listeners[lidx].msrp_ready = false;
          stream->connected_listeners[lidx].asking_failed = false;
          if (!stream->connected_listeners[lidx].acmp_connected) {
            avb_remove_talker_listener_by_index(stream, lidx);
          }
        }
        avbinfo("MSRP: listener registration aged out for stream %d "
                "(count=%u)",
                i, (unsigned)octets_to_uint(stream->connection_count, 2));
        bool should_stop = !any_listener_ready(stream) ||
                           (!msrp_alone &&
                            !any_listener_acmp_connected(stream));
        if (should_stop && stream->streaming) {
          avb_stop_stream_out(state, i);
        }
      }
      break;
    }

    /* Listener leaving — wire-level rLv. The Registrar holds the
     * registration through its LeaveTimer and a Join in that time keeps
     * it (802.1Q 10.7.8), so only AVB Lite, whose rows are one listener
     * each, acts on the Lv itself. Elsewhere the deregistration above
     * stops the stream: stopping at the Lv turned a bridge's Lv and
     * redeclaration 190 ms apart into a 3 s outage. */
    if (attr_event == mrp_attr_event_lv && !state->avb_lite) {
      avbinfo("MSRP: listener leaving stream %d (held through the leave "
              "time)",
              i);
      break;
    }
    if (attr_event == mrp_attr_event_lv) {
      int lidx = find_connected_listener(stream, src_addr);
      if (lidx >= 0) {
        avbinfo("MSRP: listener leaving stream %d", i);
        stream->connected_listeners[lidx].msrp_ready = false;
        stream->connected_listeners[lidx].asking_failed = false;
        /* Purge MSRP-only rows (never completed ACMP) on leave —
         * ACMP DISCONNECT_TX never matches them by identity, so
         * leaving them in place inflates connection_count forever.
         * ACMP-backed rows stay; DISCONNECT_TX remains authoritative
         * for those. */
        if (!stream->connected_listeners[lidx].acmp_connected) {
          avb_remove_talker_listener_by_index(stream, lidx);
        }
        bool should_stop = !any_listener_ready(stream) ||
                           (!msrp_alone &&
                            !any_listener_acmp_connected(stream));
        /* AVB Lite: the transport pass stops the stream once it serves
         * no listener. */
        if (should_stop && stream->streaming && !state->avb_lite) {
          avb_stop_stream_out(state, i);
        }
      }
      break;
    }

    /* Listener ready — Plain AVB starts only when both ACMP and MSRP
     * agree that the listener is connected/ready. Milan Talkers do
     * not maintain ACMP listener state; MSRP Listener Ready alone
     * drives streaming. */
    if (decl == msrp_listener_event_ready ||
        decl == msrp_listener_event_ready_failed) {
      int lidx = find_or_add_msrp_listener(state, stream, src_addr);
      if (lidx < 0) {
        avberr("MSRP: connected_listeners full for stream %d", i);
        break;
      }
      stream->connected_listeners[lidx].last_seen_us = esp_timer_get_time();
      bool was_ready = stream->connected_listeners[lidx].msrp_ready;
      stream->connected_listeners[lidx].msrp_ready = true;
      stream->connected_listeners[lidx].msrp_ready_live = true;
      stream->connected_listeners[lidx].asking_failed_since_us = 0;
      /* ReadyFailed is Ready with a failed listener behind it
       * (802.1Q 35.2.4.4.3): stream, and flag the failure for
       * GET_TX_STATE's REGISTERING_FAILED. */
      bool ready_failed = decl == msrp_listener_event_ready_failed;
      if (!was_ready) {
        avbinfo("MSRP: listener %s for stream %d (count=%u, acmp=%d)",
                ready_failed ? "ready_failed" : "ready", i,
                (unsigned)octets_to_uint(stream->connection_count, 2),
                stream->connected_listeners[lidx].acmp_connected);
      }
      stream->connected_listeners[lidx].asking_failed = ready_failed;
      bool should_start =
          msrp_alone
              ? stream->connected_listeners[lidx].msrp_ready
              : stream->connected_listeners[lidx].acmp_connected;
      /* AVB Lite: avb_lite_update_stream_tx_addrs starts the stream
       * once it serves a listener, a refused one must not start it. A
       * fail-back handover ends on the first one ready over Ethernet. */
      if (should_start && stream->failover_handover) {
        avb_failover_finish_handover(state, i, true);
      } else if (should_start && !stream->streaming && !state->avb_lite) {
        avb_start_stream_out(state, i);
      }
      break;
    }

    /* AskingFailed — tracked per listener so ACMP GET_TX_STATE_RESPONSE
     * can set REGISTERING_FAILED per Milan v1.3 Table 5.23 (ReadyFailed
     * is taken with Ready above). Under the §35.2.4.4.3 merge rules it
     * means NO downstream listener can receive: clear readiness and stop
     * when nothing else is ready, for both Milan and plain AVB. Only live
     * (wire-Ready-earned) readiness is cleared: journal-restored
     * readiness stays provisional through the transient AskingFailed
     * that listeners declare while booting (superfast connect), and is
     * torn down only by leave/age-out. */
    if (decl == msrp_listener_event_asking_failed) {
      int lidx = find_or_add_msrp_listener(state, stream, src_addr);
      if (lidx < 0) {
        avberr("MSRP: connected_listeners full for stream %d", i);
        break;
      }
      int64_t now_us = esp_timer_get_time();
      stream->connected_listeners[lidx].last_seen_us = now_us;
      stream->connected_listeners[lidx].asking_failed = true;
      if (stream->connected_listeners[lidx].msrp_ready_live) {
        /* Hold-down: a listener rebooting behind a bridge collapses
         * the merged declaration to AskingFailed for the few seconds
         * before its Ready returns; stopping then would leave the
         * returning listener's fast-connect with no stream to catch.
         * Clear readiness only when AskingFailed sustains past the
         * transitional window (declarations re-arrive ~1/s, so this
         * re-evaluates continuously). */
#define MSRP_ASKING_FAILED_HOLDDOWN_US (10 * 1000 * 1000)
        if (stream->connected_listeners[lidx].asking_failed_since_us == 0) {
          stream->connected_listeners[lidx].asking_failed_since_us = now_us;
        } else if (now_us -
                       stream->connected_listeners[lidx].asking_failed_since_us >
                   MSRP_ASKING_FAILED_HOLDDOWN_US) {
          stream->connected_listeners[lidx].msrp_ready = false;
          stream->connected_listeners[lidx].msrp_ready_live = false;
          stream->connected_listeners[lidx].asking_failed_since_us = 0;
          bool should_stop = !any_listener_ready(stream) ||
                             (!msrp_alone &&
                              !any_listener_acmp_connected(stream));
          if (should_stop && stream->streaming && !state->avb_lite) {
            avbinfo("MSRP: no listener can receive stream %d — stopping", i);
            avb_stop_stream_out(state, i);
          }
        }
      }
      avbinfo("MSRP: listener asking_failed for stream %d", i);
      break;
    }
    break;
  }

#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
  /* ----- Bridge MAP propagation with §35.2.4.4.3 merging -----
   * Fire when the peer's Registrar transitioned (join/leave edge)
   * OR when the peer's declaration nibble changed mid-registration
   * (e.g. Ready -> AskingFailed). For each other bridged port,
   * recompute the merged value across all remaining peers and
   * re-declare only when the merged decl actually changes. */
  if (tr == mrp_reg_transition_none && !peer_decl_changed)
    return;
  if (state->port[port].type != avb_port_type_bridged)
    return;

  msrp_propagate_listener(state, port, (const unique_id_t *)&wire->stream_id);
#else
  (void)port;
  (void)tr;
  (void)peer_decl_changed;
#endif
}

static void mrp_on_domain_registrar_change(avb_state_s *state, int port,
                                           const msrp_domain_message_s *wire,
                                           mrp_reg_transition_e tr) {
  /* ----- Endpoint-side validation — runs every RX -----
   * The network's SR-class VLAN must match our own. Mismatches mean
   * a configuration drift that will break MSRP path establishment;
   * log loudly so the operator notices. */
  uint16_t vid = octets_to_uint(wire->sr_class_vid, 2);
  uint16_t mapping_index =
      avb_msrp_mapping_index_for_class_id(wire->sr_class_id);
  uint16_t our_vid =
      octets_to_uint(state->msrp_mappings[mapping_index].vlan_id, 2);
  if ((wire->sr_class_id == 6 || wire->sr_class_id == 5) && vid != our_vid) {
    avberr("MSRP domain: class %d network VLAN %d != our VLAN %d",
           wire->sr_class_id, vid, our_vid);
  }

#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
  /* ----- Bridge MAP propagation — transition-edge only ----- */
  if (tr == mrp_reg_transition_none)
    return;
  if (state->port[port].type != avb_port_type_bridged)
    return;

  for (int y = 0; y < CONFIG_ESP_AVB_NUM_PORTS; y++) {
    if (y == port)
      continue;
    if (state->port[y].type != avb_port_type_bridged)
      continue;

    if (tr == mrp_reg_transition_deregister) {
      /* No mrp_withdraw_domain API — MSRP domain entries are
       * essentially static SR-class config (§35.2.2.10). Leave the
       * propagated copy in place; LeaveAll will eventually cycle it
       * if it's truly gone. */
      continue;
    }
    mrp_declare_domain(state, y, wire->sr_class_id, wire->sr_class_priority,
                       wire->sr_class_vid);
  }
#else
  (void)port;
  (void)tr;
#endif
}

/* A station applies its own LeaveAll to its Registrars too (802.1Q
 * §10.7.6, sLA), with a LeaveTime long enough that the access point's
 * 1 s periodic re-declarations keep every live registration IN. The
 * access point sends a LeaveAll of an attribute type only while it
 * declares some attribute of that type, and its single Lv for an
 * attribute can be lost on the air; then nothing else ages the
 * registration out, and a talker kept streaming its uplink for a
 * listener that had left minutes before. Only IN entries start the
 * timer: one already in LV keeps the peer's shorter LeaveTime. */
#define MRP_STATION_SELF_LEAVE_US (10 * 1000 * 1000)
static void mrp_station_self_leaveall(int port) {
  int64_t expiry = esp_timer_get_time() + MRP_STATION_SELF_LEAVE_US;
  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
    mrp_sm_state_t *sm = &s_msrp_talkers[port][i].sm;
    if (s_msrp_talkers[port][i].valid && sm->registrar == mrp_registrar_in) {
      mrp_registrar_step(sm, mrp_event_r_la);
      sm->leave_timer_us = expiry;
    }
  }
  for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE; i++) {
    mrp_sm_state_t *sm = &s_msrp_listeners[port][i].sm;
    if (s_msrp_listeners[port][i].valid && sm->registrar == mrp_registrar_in) {
      mrp_registrar_step(sm, mrp_event_r_la);
      sm->leave_timer_us = expiry;
    }
  }
  for (int i = 0; i < MSRP_DOMAIN_TABLE_SIZE; i++) {
    mrp_sm_state_t *sm = &s_msrp_domains[port][i].sm;
    if (s_msrp_domains[port][i].valid && sm->registrar == mrp_registrar_in) {
      mrp_registrar_step(sm, mrp_event_r_la);
      sm->leave_timer_us = expiry;
    }
  }
}

/* Dispatch rLA to the SMs of ONE attribute type on this port.
 *
 * Per 802.1Q §10.7.6 a LeaveAll event applies to all attributes of
 * the ASSOCIATED ATTRIBUTE TYPE only — not the whole port. Peers
 * (macOS in particular) split a LeaveAll cycle across several MRPDUs,
 * e.g. a Domain-only PDU carrying its own LeaveAll bit right after
 * the talker PDU re-joined its streams. A port-wide dispatch here
 * knocked the TalkerAdvertise registrar back to LV from a PDU that
 * contained no talker re-join, and the next periodic listener
 * re-declaration flapped Ready→AskingFailed, pausing the peer talker
 * for seconds every LeaveAll cycle. */
/* A station hears the access point's declarations group addressed, each
 * in its own MRPDU, and Wi-Fi does not retry group addressed frames. One
 * lost after a LeaveAll left its attribute to the next 1 s periodic
 * declaration, which raced the 1 s LeaveTime and sometimes lost
 * (observed: a talker on its failover station deregistered its listener
 * three times in a minute while streaming, the Join 10 ms to 2 s late).
 * On a station a LeaveAll's leave lasts three periodic declarations; a
 * peer's own Lv keeps the normal LeaveTime. */
#define MRP_STATION_LEAVEALL_LEAVE_US (3 * 1000 * 1000)

static bool mrp_port_wifi_station(const avb_state_s *state, int port) {
  const avb_port_s *p = &state->port[port];
  if (p->medium == avb_port_medium_wifi_ftm &&
      p->wifi_mode == avb_port_wifi_mode_sta)
    return true;
  return port == 0 && avb_net_failover_wifi();
}

/* rLA into one SM; leave_us, when not 0, replaces the LeaveTime. */
static void msrp_step_leaveall(mrp_sm_state_t *sm, int64_t leave_us) {
  mrp_sm_step(sm, mrp_event_r_la);
  if (leave_us != 0 && sm->registrar == mrp_registrar_lv)
    sm->leave_timer_us = esp_timer_get_time() + leave_us;
}

static void msrp_dispatch_leaveall(int port, msrp_attr_type_t attr_type,
                                   int64_t leave_us) {
  switch (attr_type) {
  case msrp_attr_type_talker_advertise:
  case msrp_attr_type_talker_failed:
    if (attr_type == msrp_attr_type_talker_advertise) {
      s_talker_leaveall_count[port]++;
      s_talker_leaveall_us[port] = esp_timer_get_time();
    }
    for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
      if (s_msrp_talkers[port][i].valid &&
          s_msrp_talkers[port][i].attr_type == attr_type) {
        msrp_step_leaveall(&s_msrp_talkers[port][i].sm, leave_us);
      }
    }
    break;
  case msrp_attr_type_listener:
    for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE; i++) {
      if (s_msrp_listeners[port][i].valid) {
        msrp_step_leaveall(&s_msrp_listeners[port][i].sm, leave_us);
      }
    }
    break;
  case msrp_attr_type_domain:
    for (int i = 0; i < MSRP_DOMAIN_TABLE_SIZE; i++) {
      if (s_msrp_domains[port][i].valid) {
        msrp_step_leaveall(&s_msrp_domains[port][i].sm, leave_us);
      }
    }
    break;
  default:
    break;
  }
}

/* A switch reflects our own Talker Advertise back with the value it has
 * registered (MOTU observed). A TSpec, priority or VLAN there that differs
 * from what we declare means the network kept an older FirstValue of the
 * stream; say so (once a minute), it explains a reservation that does not
 * fit the frames. DA and accumulated_latency are left out, a reflecting
 * end station rewrites those. */
static void msrp_check_own_reflection(const msrp_talker_entry_t *e,
                                      const msrp_talker_message_u *wire) {
  const talker_adv_info_s *rx = &wire->talker.info;
  const talker_adv_info_s *own = &e->wire.talker.info;
  if (e->redeclare_after_us != 0)
    return; /* our old value is still leaving */
  if (memcmp(rx->tspec_max_frame_size, own->tspec_max_frame_size, 2) == 0 &&
      memcmp(rx->tspec_max_frame_interval, own->tspec_max_frame_interval,
             2) == 0 &&
      rx->priority == own->priority &&
      memcmp(rx->vlan_id, own->vlan_id, 2) == 0)
    return;
  static int64_t last_us;
  int64_t now_us = esp_timer_get_time();
  if (last_us != 0 && now_us - last_us < 60 * 1000 * 1000)
    return;
  last_us = now_us;
  const uint8_t *sid = own->stream_id;
  avbwarn("MSRP: network reflects stream %02x%02x%02x%02x%02x%02x%02x%02x "
          "with MaxFrameSize %u interval %u priority %u, we declare %u/%u/%u",
          sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6], sid[7],
          (unsigned)octets_to_uint(rx->tspec_max_frame_size, 2),
          (unsigned)octets_to_uint(rx->tspec_max_frame_interval, 2),
          (unsigned)rx->priority,
          (unsigned)octets_to_uint(own->tspec_max_frame_size, 2),
          (unsigned)octets_to_uint(own->tspec_max_frame_interval, 2),
          (unsigned)own->priority);
}

/* Process one TALKER_ADVERTISE or TALKER_FAILED attribute, including
 * its 3pe event vector. Returns the Registrar transition (register
 * /deregister edge) so the caller can fire the MAP / application
 * callback only on transition edges, not on every RX. */
static mrp_reg_transition_e
msrp_rx_talker_attr(avb_state_s *state, int port, msrp_attr_type_t attr_type,
                    const msrp_talker_message_u *wire, eth_addr_t *src_addr) {
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
  {
    /* Bridge diagnostic: which talker attrs register per port. Cheap
     * (per declaration change cadence, not per frame). */
    const uint8_t *sid = (const uint8_t *)&wire->talker.info.stream_id;
    const uint8_t *da = (const uint8_t *)&wire->talker.info.stream_dest_addr;
    avbdebug("MSRP RX talker %s port=%d "
             "stream=%02x%02x%02x%02x%02x%02x%02x%02x "
             "da=%02x:%02x:%02x:%02x:%02x:%02x pri=%d",
             attr_type == msrp_attr_type_talker_failed ? "FAILED" : "ADV",
             port, sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6],
             sid[7], da[0], da[1], da[2], da[3], da[4], da[5],
             (int)wire->talker.info.priority);
  }
#endif
  msrp_talker_entry_t *e = msrp_talker_find_or_insert(
      state, port, (const unique_id_t *)&wire->talker.info.stream_id,
      attr_type);
  if (e == NULL)
    return mrp_reg_transition_none; /* table full */
  /* Never let a peer's declaration overwrite the value of an attribute
   * WE originate (see locally_originated). Some devices with an
   * internal bridge (MOTU 8D observed) reflect our own Talker
   * Advertise back on the ingress port with rewritten
   * accumulated_latency and stream DA; copying that value here made
   * the periodic declare see a mid-life value change and enter a
   * ~500 ms withdraw/re-declare loop, so SRP never settled. The
   * Registrar below still steps on the peer's events — only the
   * declared value is protected, and only while we declare it: once
   * withdrawn (the applicant an observer again, nothing held back) our
   * value is off the wire and the peer's is the stream's again. Kept,
   * the stale value made a bridge read its next declaration of the same
   * stream ID, hours later, as a mid-life change: a station's failover
   * waited 1.5 s in quarantine. */
  if (e->locally_originated && !e->declare_held &&
      e->redeclare_after_us == 0 &&
      (e->sm.applicant == mrp_applicant_vo ||
       e->sm.applicant == mrp_applicant_ao ||
       e->sm.applicant == mrp_applicant_qo))
    e->locally_originated = false;
  if (!e->locally_originated) {
    memcpy(&e->wire, wire, sizeof(*wire));
  } else if (attr_type == msrp_attr_type_talker_advertise) {
    msrp_check_own_reflection(e, wire);
  }
  e->last_refresh_us = esp_timer_get_time();
  if (src_addr != NULL)
    memcpy(e->src_mac, src_addr, ETH_ADDR_LEN);
  /* Failed carries nine extra FirstValue bytes before its events. */
  int e1, e2, e3;
  uint8_t event_data = attr_type == msrp_attr_type_talker_failed
                           ? wire->talker_failed.event_data[0]
                           : wire->talker.event_data[0];
  three_pe_to_int(event_data, &e1, &e2, &e3);
  /* For MSRP, num_vals is almost always 1, so only the first event
   * in the first 3pe slot is meaningful. The remaining e2/e3 carry
   * 6 (no-op) per the spec when num_vals < 3. */
  mrp_registrar_state_e before = e->sm.registrar;
  mrp_sm_step(&e->sm, mrp_3pe_to_event(e1));
  mrp_reg_transition_e trans = mrp_reg_transition(before, e->sm.registrar);
  if (attr_type == msrp_attr_type_talker_failed &&
      trans == mrp_reg_transition_register &&
      (!e->failure_logged ||
       e->logged_failure_code != wire->talker_failed.failure_code)) {
    const uint8_t *sid = wire->talker.info.stream_id;
    e->failure_logged = true;
    e->logged_failure_code = wire->talker_failed.failure_code;
    ESP_LOGW("avb_srp",
             "MSRP: TALKER_FAILED registered for stream "
             "%02x%02x%02x%02x%02x%02x%02x%02x, code=%u",
             sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6], sid[7],
             wire->talker_failed.failure_code);
  }
  if (attr_type == msrp_attr_type_talker_advertise &&
      trans == mrp_reg_transition_register) {
    msrp_talker_entry_t *failed = msrp_talker_find(
        port, (const unique_id_t *)&wire->talker.info.stream_id,
        msrp_attr_type_talker_failed);
    if (failed != NULL)
      failed->failure_logged = false;
  }
  /* §35.2.4: TALKER_ADVERTISE and TALKER_FAILED are alternate
   * declarations of the same Talker attribute, so registering one
   * displaces the other. Without this a transient TALKER_FAILED
   * latches forever — the bridge sends no Failed-type PDUs once
   * healthy, so no per-type LeaveAll ever ages the stale registrar
   * out, and decl_event keeps reporting ReadyFailed. */
  /* AVB Lite keeps both: a talker refuses one listener with a unicast
   * Talker Failed while its broadcast declaration stays Advertise, and
   * the Failed takes precedence until withdrawn or aged out (§6 item
   * 10, see avb_input_stream_decl_event). */
  if (!state->avb_lite && (e->sm.registrar == mrp_registrar_in ||
                           e->sm.registrar == mrp_registrar_lv)) {
    msrp_attr_type_t twin_type = (attr_type == msrp_attr_type_talker_failed)
                                     ? msrp_attr_type_talker_advertise
                                     : msrp_attr_type_talker_failed;
    msrp_talker_entry_t *twin = msrp_talker_find(
        port, (const unique_id_t *)&wire->talker.info.stream_id, twin_type);
    if (twin != NULL && twin->sm.registrar != mrp_registrar_mt) {
      mrp_on_talker_registrar_change(state, port, twin_type, &twin->wire,
                                     mrp_reg_transition_deregister, NULL);
      twin->sm.registrar = mrp_registrar_mt;
      ESP_LOGW("avb_srp", "MSRP: talker %s displaced stale %s registration",
               (attr_type == msrp_attr_type_talker_failed) ? "FAILED"
                                                           : "ADVERTISE",
               (attr_type == msrp_attr_type_talker_failed) ? "ADVERTISE"
                                                           : "FAILED");
    }
  }
  return trans;
}

#ifdef CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS
/* ---- Wi-Fi unicast stream re-addressing: resolved lookup table -------
 *
 * 802.11 penalises group addressed frames in both directions, so AVTP
 * streams crossing the Wi-Fi hop are re-addressed to an individual MAC
 * and restored on the wired side. See ESP_AVB_WIFI_UNICAST_STREAMS.
 *
 * The mapping is a join of two MSRP tables that the stack already
 * maintains, so nothing new goes on the wire:
 *   Talker Advertise  -> stream_id -> stream_dest_addr (the MAAP group DA)
 *   Listener Ready    -> stream_id -> peer_mac         (the declaring STA)
 * Resolving that join per frame would mean two table scans at up to
 * 8000 fps, so it is precomputed here on declaration change and the
 * data plane only reads the result.
 *
 * The lookup is keyed on the destination MAC rather than the AVTPDU
 * stream_id: IEEE 802.1Q 35.2.2.8.3 states "Only one Stream is allowed
 * per destination_address", so the DA is already a unique stream key,
 * and it sits at frame offset 0, in the cache line the RX callback
 * has touched anyway, whereas stream_id is at offset 22 on a
 * VLAN-tagged frame. s_ucast_idx direct-maps the last DA octet (MAAP
 * hands out contiguous ranges, so it discriminates well) to a slot,
 * and the full 6 octets are verified on hit. A miss leaves the frame
 * untouched, which is always safe. */
#define AVB_WIFI_UCAST_TABLE_SIZE MSRP_LISTENER_TABLE_SIZE

typedef struct {
  bool valid;
  eth_addr_t da;            /* MAAP group address carried on the wire */
  eth_addr_t sta;           /* individual address of the wireless Listener */
  unique_id_t stream_id;
} avb_wifi_ucast_entry_t;

static avb_wifi_ucast_entry_t s_ucast[AVB_WIFI_UCAST_TABLE_SIZE];
static uint8_t s_ucast_idx[256];   /* da[5] -> slot+1, 0 = empty */

const uint8_t *msrp_wifi_ucast_lookup_da(const uint8_t *da) {
  uint8_t i = s_ucast_idx[da[ETH_ADDR_LEN - 1]];
  if (i == 0) return NULL;
  const avb_wifi_ucast_entry_t *e = &s_ucast[i - 1];
  if (!e->valid || memcmp(e->da, da, ETH_ADDR_LEN) != 0) return NULL;
  return e->sta;
}

/* Uplink restore table (AVB Wireless profile 3.3): a wireless talker
 * transmits to the BSSID on the air but advertises a MAAP destination
 * in SRP; the bridge restores that advertised DA on wired egress. The
 * mapping comes from Talker Advertise entries registered on the Wi-Fi
 * port, stream_id -> stream_dest_addr, group addressed only. */
typedef struct {
  bool valid;
  unique_id_t stream_id;
  eth_addr_t da; /* advertised MAAP destination */
} avb_wifi_restore_entry_t;

static avb_wifi_restore_entry_t s_restore_tbl[MSRP_TALKER_TABLE_SIZE];

const uint8_t *msrp_wifi_ucast_lookup_stream(const uint8_t *stream_id) {
  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
    if (s_restore_tbl[i].valid &&
        memcmp(s_restore_tbl[i].stream_id, stream_id, UNIQUE_ID_LEN) == 0) {
      return s_restore_tbl[i].da;
    }
  }
  return NULL;
}

/* Recompute the join. Cheap and called only on declaration change.
 * The data plane reads the tables without a lock, so the join is built
 * aside and only changed entries are written back: clearing them in
 * place sent every frame that arrived mid-rebuild out group addressed,
 * buffered to the DTIM and late at the station. */
static avb_wifi_ucast_entry_t s_next_ucast[AVB_WIFI_UCAST_TABLE_SIZE];
static uint8_t s_next_ucast_idx[256];
static avb_wifi_restore_entry_t s_next_restore[MSRP_TALKER_TABLE_SIZE];

static void msrp_wifi_ucast_build(int wifi_port);

void msrp_wifi_ucast_refresh(int wifi_port) {
  memset(s_next_ucast, 0, sizeof(s_next_ucast));
  memset(s_next_ucast_idx, 0, sizeof(s_next_ucast_idx));
  memset(s_next_restore, 0, sizeof(s_next_restore));
  if (wifi_port >= 0 && wifi_port < CONFIG_ESP_AVB_NUM_PORTS)
    msrp_wifi_ucast_build(wifi_port);

  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
    if (memcmp(&s_restore_tbl[i], &s_next_restore[i],
               sizeof(s_next_restore[i])) == 0)
      continue;
    s_restore_tbl[i].valid = false;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    memcpy(s_restore_tbl[i].stream_id, s_next_restore[i].stream_id,
           UNIQUE_ID_LEN);
    memcpy(s_restore_tbl[i].da, s_next_restore[i].da, ETH_ADDR_LEN);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    s_restore_tbl[i].valid = s_next_restore[i].valid;
  }
  for (int i = 0; i < AVB_WIFI_UCAST_TABLE_SIZE; i++) {
    if (memcmp(&s_ucast[i], &s_next_ucast[i], sizeof(s_next_ucast[i])) == 0)
      continue;
    s_ucast[i].valid = false;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    memcpy(s_ucast[i].da, s_next_ucast[i].da, ETH_ADDR_LEN);
    memcpy(s_ucast[i].sta, s_next_ucast[i].sta, ETH_ADDR_LEN);
    memcpy(s_ucast[i].stream_id, s_next_ucast[i].stream_id, UNIQUE_ID_LEN);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    s_ucast[i].valid = s_next_ucast[i].valid;
  }
  for (int i = 0; i < 256; i++) {
    if (s_ucast_idx[i] != s_next_ucast_idx[i])
      s_ucast_idx[i] = s_next_ucast_idx[i];
  }
}

static void msrp_wifi_ucast_build(int wifi_port) {

  /* Restore table: Talker Advertise entries registered on the Wi-Fi
   * port are wireless talkers, record their advertised (group)
   * destination so wired egress can restore it. */
  for (int ti = 0; ti < MSRP_TALKER_TABLE_SIZE; ti++) {
    const msrp_talker_entry_t *te = &s_msrp_talkers[wifi_port][ti];
    if (!te->valid) continue;
    const uint8_t *da = (const uint8_t *)&te->wire.talker.info.stream_dest_addr;
    if ((da[0] & 0x01) == 0) continue; /* already individual, nothing to restore */
    memcpy(s_next_restore[ti].stream_id, &te->wire.talker.info.stream_id,
           UNIQUE_ID_LEN);
    memcpy(s_next_restore[ti].da, da, ETH_ADDR_LEN);
    s_next_restore[ti].valid = true;
  }

  int n = 0;
  for (int li = 0; li < MSRP_LISTENER_TABLE_SIZE && n < AVB_WIFI_UCAST_TABLE_SIZE;
       li++) {
    const msrp_listener_entry_t *le = &s_msrp_listeners[wifi_port][li];
    if (!le->valid) continue;
    /* Only Ready / Ready Failed mean the peer actually wants the stream. */
    if (le->peer_decl != msrp_listener_event_ready &&
        le->peer_decl != msrp_listener_event_ready_failed) continue;
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
    /* Nor is a stream the Wi-Fi admission refused served. */
    if (msrp_wifi_admission_refused((const unique_id_t *)&le->wire.stream_id))
      continue;
#endif
    /* A declarer with no recorded source MAC cannot be targeted. */
    static const eth_addr_t zero_mac = {0};
    if (memcmp(le->peer_mac, zero_mac, ETH_ADDR_LEN) == 0) continue;

    /* Find the Talker Advertise for this stream on any port to learn the
     * MAAP destination address the frames actually carry. */
    const eth_addr_t *da = NULL;
    for (int p = 0; p < CONFIG_ESP_AVB_NUM_PORTS && da == NULL; p++) {
      for (int ti = 0; ti < MSRP_TALKER_TABLE_SIZE; ti++) {
        const msrp_talker_entry_t *te = &s_msrp_talkers[p][ti];
        if (!te->valid) continue;
        if (memcmp(&te->wire.talker.info.stream_id, &le->wire.stream_id,
                   UNIQUE_ID_LEN) != 0) continue;
        da = &te->wire.talker.info.stream_dest_addr;
        break;
      }
    }
    if (da == NULL) continue;
    /* Only group addressed streams need re-addressing. */
    if (((*da)[0] & 0x01) == 0) continue;

    memcpy(s_next_ucast[n].da, *da, ETH_ADDR_LEN);
    memcpy(s_next_ucast[n].sta, le->peer_mac, ETH_ADDR_LEN);
    memcpy(s_next_ucast[n].stream_id, &le->wire.stream_id, UNIQUE_ID_LEN);
    s_next_ucast[n].valid = true;
    /* Last writer wins on an index collision; the full-DA verify in the
     * lookup turns a collision into a miss, not a misdelivery. */
    s_next_ucast_idx[s_next_ucast[n].da[ETH_ADDR_LEN - 1]] = (uint8_t)(n + 1);
    n++;
  }
}
#endif /* CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS */

#ifdef CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS
/* Port index of the Wi-Fi port, or -1. The re-addressing tables only
 * concern that port. */
static int msrp_wifi_port_of(const avb_state_s *state) {
  if (state == NULL) return -1;
  for (int i = 0; i < CONFIG_ESP_AVB_NUM_PORTS; i++) {
    if (state->port[i].medium == avb_port_medium_wifi_ftm) return i;
  }
  return -1;
}
#endif

#if defined(CONFIG_ESP_AVB_ROLE_BRIDGE) && \
    defined(CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS)
/* ---- Wi-Fi port admission (profiles/avb_wireless.md §4) --------------
 *
 * 802.11 charges every frame airtime to contend for the medium and to be
 * acknowledged, whatever its size, so the Wi-Fi port admits by frames a
 * second as well as by bandwidth. A stream is admitted when a listener
 * station first declares for it: its frames a second (MaxIntervalFrames
 * times its class's intervals) must stay within the frame budget, and
 * its bandwidth within 75 % of the link, both summed over every admitted
 * stream. One that does not fit gets Talker Failed with
 * insufficient_bandwidth toward the Wi-Fi port until room frees. The data
 * plane re-addresses each stream to one station, so each admitted stream
 * counts one copy; the merged MSRP registration on the port does not tell
 * further stations apart. */
#define AVB_WIFI_ADMISSION_SIZE MSRP_LISTENER_TABLE_SIZE

typedef struct {
  bool valid;
  bool wanted;
  bool refused;
  bool refusal_declared; /* our Talker Failed is on the Wi-Fi port */
  unique_id_t stream_id;
  uint32_t frames_per_s;
  uint32_t bps;
} avb_wifi_admission_t;

static avb_wifi_admission_t s_wifi_admission[AVB_WIFI_ADMISSION_SIZE];
static uint32_t s_wifi_frames_committed;

static bool msrp_wifi_admission_refused(const unique_id_t *stream_id) {
  for (int i = 0; i < AVB_WIFI_ADMISSION_SIZE; i++) {
    const avb_wifi_admission_t *admission = &s_wifi_admission[i];
    if (admission->valid && admission->refused &&
        memcmp(admission->stream_id, stream_id, UNIQUE_ID_LEN) == 0)
      return true;
  }
  return false;
}

uint32_t msrp_wifi_frame_budget(void) {
  return (uint32_t)CONFIG_ESP_AVB_WIFI_DELIVERABLE_FRAMES * 3u / 4u;
}

uint32_t msrp_wifi_frames_committed(void) { return s_wifi_frames_committed; }

/* The registered Talker Advertise for a stream on a port other than the
 * Wi-Fi one, or NULL. */
static const msrp_talker_entry_t *
msrp_wifi_upstream_talker(int wifi_port, const unique_id_t *stream_id) {
  for (int p = 0; p < CONFIG_ESP_AVB_NUM_PORTS; p++) {
    if (p != wifi_port && mrp_talker_advertise_active(p, stream_id))
      return msrp_talker_find(p, stream_id, msrp_attr_type_talker_advertise);
  }
  return NULL;
}

/* Declare a stream toward the Wi-Fi port from its upstream Talker
 * Advertise, as Talker Failed when refused. */
static void msrp_wifi_admission_declare(avb_state_s *state, int wifi_port,
                                        const msrp_talker_entry_t *talker,
                                        bool refused) {
  const talker_adv_info_s *info = &talker->wire.talker.info;
  const unique_id_t *stream_id = (const unique_id_t *)&info->stream_id;
  uint16_t mfs = (uint16_t)octets_to_uint(info->tspec_max_frame_size, 2);
  uint16_t mfi = (uint16_t)octets_to_uint(info->tspec_max_frame_interval, 2);
  bool class_b = info->priority != 3;
  uint32_t latency_ns = (uint32_t)octets_to_uint(info->accumulated_latency, 4) +
                        avb_port_forwarding_latency_ns(&state->port[wifi_port]);
  mrp_withdraw_talker(state, wifi_port, stream_id);
  if (refused) {
    mrp_declare_talker_failed(state, wifi_port, stream_id,
                              &info->stream_dest_addr, info->vlan_id, mfs, mfi,
                              insufficient_bandwidth, class_b, NULL);
    mrp_patch_egress_accumulated_latency(
        wifi_port, stream_id, msrp_attr_type_talker_failed, latency_ns);
  } else {
    mrp_declare_talker_advertise(state, wifi_port, stream_id,
                                 &info->stream_dest_addr, info->vlan_id, mfs,
                                 mfi, class_b);
    mrp_patch_egress_accumulated_latency(
        wifi_port, stream_id, msrp_attr_type_talker_advertise, latency_ns);
  }
}

static void msrp_wifi_admission_update(avb_state_s *state, int wifi_port) {
  if (state == NULL || wifi_port < 0)
    return;
  s_wifi_admission_port = wifi_port;
  bool decided = false;
  for (int i = 0; i < AVB_WIFI_ADMISSION_SIZE; i++)
    s_wifi_admission[i].wanted = false;

  /* The streams listener stations declare for, with their cost. */
  for (int li = 0; li < MSRP_LISTENER_TABLE_SIZE; li++) {
    const msrp_listener_entry_t *le = &s_msrp_listeners[wifi_port][li];
    if (!le->valid || le->peer_decl == msrp_listener_event_ignore ||
        (le->sm.registrar != mrp_registrar_in &&
         le->sm.registrar != mrp_registrar_lv))
      continue;
    const unique_id_t *stream_id = (const unique_id_t *)&le->wire.stream_id;
    const msrp_talker_entry_t *talker =
        msrp_wifi_upstream_talker(wifi_port, stream_id);
    if (talker == NULL)
      continue;
    const talker_adv_info_s *info = &talker->wire.talker.info;
    bool class_a = info->priority == 3;
    if (class_a && !msrp_wifi_class_a_allowed(state))
      continue; /* refused for its class when propagated */
    uint32_t mfs = octets_to_uint(info->tspec_max_frame_size, 2);
    uint32_t mfi = octets_to_uint(info->tspec_max_frame_interval, 2);
    if (mfi == 0)
      mfi = 1;
    uint32_t intervals = class_a ? 8000u : 4000u;
    avb_wifi_admission_t *slot = NULL, *spare = NULL;
    for (int i = 0; i < AVB_WIFI_ADMISSION_SIZE; i++) {
      avb_wifi_admission_t *admission = &s_wifi_admission[i];
      if (admission->valid &&
          memcmp(admission->stream_id, stream_id, UNIQUE_ID_LEN) == 0) {
        slot = admission;
        break;
      }
      if (!admission->valid && spare == NULL)
        spare = admission;
    }
    if (slot == NULL) {
      if (spare == NULL)
        continue;
      slot = spare;
      memset(slot, 0, sizeof(*slot));
      memcpy(slot->stream_id, stream_id, UNIQUE_ID_LEN);
      slot->valid = true;
      slot->refused = true; /* not admitted yet */
    }
    slot->wanted = true;
    slot->frames_per_s = mfi * intervals;
    slot->bps = (mfs + 42u) * mfi * intervals * 8u; /* framing, 34.4 */
  }

  /* Admitted streams keep their place; the rest are admitted in table
   * order while they fit. */
  uint32_t budget = msrp_wifi_frame_budget();
  uint64_t cap_bps =
      (uint64_t)avb_srp_admission_link_rate_bps(wifi_port) * 3u / 4u;
  uint32_t frames = 0;
  uint64_t bps = 0;
  for (int i = 0; i < AVB_WIFI_ADMISSION_SIZE; i++) {
    const avb_wifi_admission_t *admission = &s_wifi_admission[i];
    if (admission->valid && admission->wanted && !admission->refused) {
      frames += admission->frames_per_s;
      bps += admission->bps;
    }
  }
  for (int i = 0; i < AVB_WIFI_ADMISSION_SIZE; i++) {
    avb_wifi_admission_t *admission = &s_wifi_admission[i];
    const uint8_t *sid = admission->stream_id;
    if (!admission->valid)
      continue;
    const msrp_talker_entry_t *talker =
        msrp_wifi_upstream_talker(wifi_port, (const unique_id_t *)sid);
    if (!admission->wanted) {
      /* No station wants it any more: release it, and lift a refusal so
       * a later station can try again. */
      if (admission->refusal_declared && talker != NULL)
        msrp_wifi_admission_declare(state, wifi_port, talker, false);
      if (!admission->refused)
        avbinfo("Wi-Fi admission: released stream "
                "%02x%02x%02x%02x%02x%02x%02x%02x, %u frames/s",
                sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6],
                sid[7], (unsigned)admission->frames_per_s);
      admission->valid = false;
      continue;
    }
    if (!admission->refused || talker == NULL)
      continue;
    bool fits = frames + admission->frames_per_s <= budget &&
                bps + admission->bps <= cap_bps;
    if (fits) {
      admission->refused = false;
      frames += admission->frames_per_s;
      bps += admission->bps;
      avbinfo("Wi-Fi admission: admitted stream "
              "%02x%02x%02x%02x%02x%02x%02x%02x, %u frames/s (%u of %u), "
              "%u kbit/s (%u of %u)",
              sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6], sid[7],
              (unsigned)admission->frames_per_s, (unsigned)frames,
              (unsigned)budget,
              (unsigned)(admission->bps / 1000), (unsigned)(bps / 1000),
              (unsigned)(cap_bps / 1000));
      if (admission->refusal_declared)
        msrp_wifi_admission_declare(state, wifi_port, talker, false);
      admission->refusal_declared = false;
      msrp_propagate_listener(state, wifi_port, (const unique_id_t *)sid);
      decided = true;
    } else if (!admission->refusal_declared) {
      avbwarn("Wi-Fi admission: refused stream "
              "%02x%02x%02x%02x%02x%02x%02x%02x, insufficient_bandwidth: "
              "%u frames/s on %u of %u, %u kbit/s on %u of %u",
              sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6], sid[7],
              (unsigned)admission->frames_per_s, (unsigned)frames,
              (unsigned)budget,
              (unsigned)(admission->bps / 1000), (unsigned)(bps / 1000),
              (unsigned)(cap_bps / 1000));
      msrp_wifi_admission_declare(state, wifi_port, talker, true);
      admission->refusal_declared = true;
      /* Its listener stations now count as Asking Failed upstream. */
      msrp_propagate_listener(state, wifi_port, (const unique_id_t *)sid);
      decided = true;
    }
  }
  s_wifi_frames_committed = frames;
  if (decided)
    msrp_wifi_ucast_refresh(wifi_port);
}
#endif

/* Process one LISTENER attribute. */
static mrp_reg_transition_e
msrp_rx_listener_attr(int port, const msrp_listener_message_s *wire,
                      bool *peer_decl_changed_out,
                      const eth_addr_t *src_addr) {
  msrp_listener_entry_t *e =
      msrp_listener_find_or_insert(port, (const unique_id_t *)&wire->stream_id);
  if (e == NULL) {
    if (peer_decl_changed_out)
      *peer_decl_changed_out = false;
    return mrp_reg_transition_none;
  }
  memcpy(&e->wire, wire, sizeof(*wire));
  if (src_addr != NULL) {
    memcpy(e->peer_mac, *src_addr, ETH_ADDR_LEN);
  }
  e->last_refresh_us = esp_timer_get_time();
  /* event_decl_data[0] carries both the 3pe attribute event and the
   * 4pe listener-declaration nibble. Decode the attribute event. */
  int e1, e2, e3;
  three_pe_to_int(wire->event_decl_data[0].event, &e1, &e2, &e3);
  mrp_registrar_state_e before = e->sm.registrar;
  mrp_sm_step(&e->sm, mrp_3pe_to_event(e1));
  /* Track the peer's declaration nibble (asking_failed / ready /
   * ready_failed) separately from our outbound decl_event. Bridge
   * MAP needs the peer-side value to compute §35.2.4.4.3 merges
   * across ports without confusing it with our own egress decl. */
  msrp_listener_event_t new_peer_decl =
      (msrp_listener_event_t)wire->event_decl_data[1].declaration.event1;
  if (peer_decl_changed_out) {
    *peer_decl_changed_out = (new_peer_decl != e->peer_decl);
  }
  e->peer_decl = new_peer_decl;
  return mrp_reg_transition(before, e->sm.registrar);
}

/* Process one DOMAIN attribute. */
static mrp_reg_transition_e
msrp_rx_domain_attr(int port, const msrp_domain_message_s *wire) {
  msrp_domain_entry_t *e = msrp_domain_find_or_insert(port, wire->sr_class_id);
  if (e == NULL)
    return mrp_reg_transition_none;
  memcpy(&e->wire, wire, sizeof(*wire));
  int e1, e2, e3;
  three_pe_to_int(wire->attr_event[0], &e1, &e2, &e3);
  mrp_registrar_state_e before = e->sm.registrar;
  mrp_sm_step(&e->sm, mrp_3pe_to_event(e1));
  return mrp_reg_transition(before, e->sm.registrar);
}

/* Walk an inbound MSRP buffer and dispatch SM events + fire the
 * on_*_registrar_change application callbacks for each attribute.
 * Single MSRP RX entry point — avb_process_rx_message just calls
 * here. */
/* FirstValue wire length per MSRP attribute type (§35.2.2.8). */
static int msrp_first_value_len(uint8_t attr_type) {
  switch (attr_type) {
  case msrp_attr_type_talker_advertise:
    return 25;
  case msrp_attr_type_talker_failed:
    return 34;
  case msrp_attr_type_listener:
    return 8;
  case msrp_attr_type_domain:
    return 4;
  default:
    return -1;
  }
}

/* Add a small integer to a big-endian byte field (stream_id / DA
 * increments for packed vector values, §35.2.2.8.1). */
static void msrp_be_add(uint8_t *buf, int len, uint32_t add) {
  for (int i = len - 1; i >= 0 && add; i--) {
    uint32_t s = (uint32_t)buf[i] + (add & 0xFF);
    buf[i] = (uint8_t)s;
    add = (add >> 8) + (s >> 8);
  }
}

/* Safety cap on packed values processed per vector. */
#define MSRP_RX_MAX_VALUES 64

void mrp_rx_msrp(avb_state_s *state, int port, msrp_msgbuf_s *msg,
                 size_t length, eth_addr_t *src_addr) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return;
  /* Parse what was received. messages_raw[] only sizes the struct; the
   * PDU sits in the AVB_MAX_RX_MSG_LEN receive buffer. Bounded by the
   * struct, every message longer than 200 bytes was dropped as
   * malformed: a switch's Talker Advertise list for 13 talkers (342
   * bytes) registered none of them, and listeners declared Asking
   * Failed for streams that were there. */
  size_t raw_len = length > 1 ? length - 1 : 0; /* after ProtocolVersion */
  if (raw_len > AVB_MAX_RX_MSG_LEN - 1)
    raw_len = AVB_MAX_RX_MSG_LEN - 1;

  /* An MRPDU carries a sequence of MESSAGES (attr_type + attr_len +
   * attr_list_len + AttributeList); each AttributeList carries one or
   * more VECTOR ATTRIBUTES (VectorHeader + FirstValue + packed event
   * vectors), terminated by a 2-byte EndMark. Bridges pack their whole
   * table into multi-vector, multi-value PDUs after a LeaveAll — the
   * previous implementation processed only the FIRST vector's FIRST
   * value of each message and skipped the rest, so devices that joined
   * an established network never registered attributes that happened
   * to land later in the list (observed: a talker's advertise was the
   * 5th vector of the bridge's re-declaration and its listeners stayed
   * AskingFailed forever). */
  const uint8_t *raw = msg->messages_raw;
  int offset = 0;
  uint8_t leaveall_types = 0; /* bitmask of attr types already dispatched */

  while ((size_t)offset + 4 <= raw_len) {
    uint8_t attr_type = raw[offset];
    if (attr_type == msrp_attr_type_none)
      break;
    size_t list_len = ((size_t)raw[offset + 2] << 8) | raw[offset + 3];
    size_t list_end = (size_t)offset + 4 + list_len;
    if (list_end > raw_len)
      break; /* malformed length */
    int fv_len = msrp_first_value_len(attr_type);
    if (fv_len < 0) {
      offset = (int)list_end;
      continue; /* unknown attr type — skip whole message */
    }

    size_t voff = (size_t)offset + 4;
    while (voff + 2 <= list_end) {
      uint16_t vh = ((uint16_t)raw[voff] << 8) | raw[voff + 1];
      if (vh == 0)
        break; /* EndMark */
      bool leaveall = (vh & 0x2000) != 0;
      int num_vals = vh & 0x1FFF;
      int n3 = (num_vals + 2) / 3;
      int n4 = (attr_type == msrp_attr_type_listener) ? (num_vals + 3) / 4 : 0;
      size_t vec_len = 2 + (size_t)fv_len + (size_t)n3 + (size_t)n4;
      if (voff + vec_len > list_end)
        break; /* malformed vector */

      /* LeaveAll fires once per attribute type per PDU and applies
       * only to that type's SMs (see msrp_dispatch_leaveall). Must be
       * processed BEFORE the empty-vector skip: a pure-LeaveAll
       * vector (LeaveAll bit + NumberOfValues=0, no events) is legal
       * §10.8.1.2 encoding — the MOTU AVB switch emits exactly that,
       * and dropping it as malformed meant we never saw its LeaveAll,
       * so our 1 s periodic re-join raced its ~600 ms LeaveTimer and
       * our registrations flapped every LeaveAll cycle. Arm the
       * JoinTimer so anxious applicants re-declare within JoinTime
       * (200 ms), inside any spec-legal LeaveTimer. */
      if (leaveall && !state->avb_lite && attr_type < 8 &&
          !(leaveall_types & (1u << attr_type))) {
        msrp_dispatch_leaveall(port, attr_type,
                               mrp_port_wifi_station(state, port)
                                   ? MRP_STATION_LEAVEALL_LEAVE_US
                                   : 0);
        leaveall_types |= (1u << attr_type);
        mrp_port_arm_join_timer(state, port);
      }

      if (num_vals == 0) {
        voff += vec_len; /* pure-LeaveAll vector — no values to decode */
        continue;
      }

      const uint8_t *fv = &raw[voff + 2];
      const uint8_t *pe3 = fv + fv_len;
      const uint8_t *pe4 = pe3 + n3;

      int cap = num_vals > MSRP_RX_MAX_VALUES ? MSRP_RX_MAX_VALUES : num_vals;
      for (int v = 0; v < cap; v++) {
        int e1, e2, e3;
        three_pe_to_int(pe3[v / 3], &e1, &e2, &e3);
        int ev = (v % 3 == 0) ? e1 : (v % 3 == 1) ? e2 : e3;

        switch (attr_type) {
        case msrp_attr_type_domain: {
          if (v > 0)
            break; /* packed domain values not expected; first only */
          msrp_domain_message_s wire;
          memset(&wire, 0, sizeof(wire));
          memcpy(&wire.header, &raw[offset], 4);
          wire.header.vechead_num_vals = 1;
          memcpy(&wire.sr_class_id, fv, 4);
          wire.attr_event[0] = int_to_3pe(ev, 0, 0);
          mrp_reg_transition_e tr = msrp_rx_domain_attr(port, &wire);
          /* Fire unconditionally: the callback runs endpoint validation
           * every RX and gates MAP propagation on `tr` internally. */
          mrp_on_domain_registrar_change(state, port, &wire, tr);
          break;
        }
        case msrp_attr_type_talker_advertise:
        case msrp_attr_type_talker_failed: {
          msrp_talker_message_u wire;
          memset(&wire, 0, sizeof(wire));
          memcpy(&wire.header, &raw[offset], 4);
          wire.header.vechead_num_vals = 1;
          memcpy(&wire.talker.info, fv, (size_t)fv_len);
          /* Packed value v = FirstValue with stream_id AND DA + v. */
          msrp_be_add(wire.talker.info.stream_id, UNIQUE_ID_LEN, (uint32_t)v);
          msrp_be_add((uint8_t *)&wire.talker.info.stream_dest_addr,
                      ETH_ADDR_LEN, (uint32_t)v);
          if (attr_type == msrp_attr_type_talker_advertise)
            wire.talker.event_data[0] = int_to_3pe(ev, 0, 0);
          else
            wire.talker_failed.event_data[0] = int_to_3pe(ev, 0, 0);
          mrp_reg_transition_e tr =
              msrp_rx_talker_attr(state, port, attr_type, &wire, src_addr);
          mrp_on_talker_registrar_change(state, port, attr_type, &wire, tr,
                                         src_addr);
#ifdef CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS
          /* A Talker Advertise supplies the stream's MAAP destination,
           * one half of the re-addressing join. */
          msrp_wifi_ucast_refresh(msrp_wifi_port_of(state));
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
          msrp_wifi_admission_update(state, msrp_wifi_port_of(state));
#endif
#endif
          break;
        }
        case msrp_attr_type_listener: {
          msrp_listener_message_s wire;
          memset(&wire, 0, sizeof(wire));
          memcpy(&wire.header, &raw[offset], 4);
          wire.header.vechead_num_vals = 1;
          memcpy(&wire.stream_id, fv, UNIQUE_ID_LEN);
          msrp_be_add((uint8_t *)&wire.stream_id, UNIQUE_ID_LEN, (uint32_t)v);
          wire.event_decl_data[0].event = int_to_3pe(ev, 0, 0);
          /* 4pe declaration for value v: 2-bit fields packed MSB-first. */
          uint8_t d4 = pe4[v / 4];
          uint8_t decl = (d4 >> (6 - 2 * (v % 4))) & 0x3;
          wire.event_decl_data[1].declaration.event1 = decl;
          bool peer_decl_changed = false;
          mrp_reg_transition_e tr =
              msrp_rx_listener_attr(port, &wire, &peer_decl_changed,
                                    src_addr);
          mrp_on_listener_registrar_change(state, port, &wire, tr,
                                           peer_decl_changed, src_addr);
#ifdef CONFIG_ESP_AVB_WIFI_UNICAST_STREAMS
          /* A Listener declaration supplies the other half: which STA
           * wants the stream. */
          msrp_wifi_ucast_refresh(msrp_wifi_port_of(state));
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
          msrp_wifi_admission_update(state, msrp_wifi_port_of(state));
#endif
#endif
          break;
        }
        default:
          break;
        }
      }
      voff += vec_len;
    }
    offset = (int)list_end;
  }
}

/* ----- §6b  SM-driven origination entry points -----
 *
 * Called by avb.c when local stream state changes (talker starts,
 * listener subscribes, etc.). Drives the matching Applicant via
 * the appropriate local-origin event and arms the JoinTimer. */

/* Applicant states that send on the next tx! (Table 10-3). */
static bool mrp_applicant_will_send(mrp_applicant_state_e applicant) {
  return applicant == mrp_applicant_vp || applicant == mrp_applicant_vn ||
         applicant == mrp_applicant_an || applicant == mrp_applicant_aa ||
         applicant == mrp_applicant_la;
}

/* A local event that leaves the Applicant newly due to send makes the
 * first send go out at once in AVB Lite; mrp_lite_flush sends the
 * second JoinTime later. */
static void mrp_lite_note_local(const mrp_sm_state_t *sm,
                                mrp_applicant_state_e before,
                                int64_t *next_tx_us) {
  if (sm->applicant != before && mrp_applicant_will_send(sm->applicant))
    *next_tx_us = esp_timer_get_time();
}

/* Local withdrawal. AVB Lite sends a withdrawn declaration once with Lv
 * (profiles/avb_lite.md §6): Lv! from VN or AN would go to LO and send
 * nothing although a declaration may already be out, so take LA, which
 * sends one Lv. */
static void mrp_withdraw_step(mrp_sm_state_t *sm) {
  mrp_applicant_state_e before = sm->applicant;
  mrp_applicant_step(sm, mrp_event_lv);
  if (s_mrp_lite &&
      (before == mrp_applicant_vn || before == mrp_applicant_an))
    sm->applicant = mrp_applicant_la;
}

/* FailureInformation Bridge ID for a failure this node detects: an
 * AVB Lite endpoint gives priority 0 followed by its MAC address
 * (profiles/avb_lite.md §6, Declaration content); otherwise the EUI-64
 * form used so far. */
static void mrp_own_failure_bridge_id(avb_state_s *state, uint8_t *out) {
  const uint8_t *mac = (const uint8_t *)state->port[0].internal_mac_addr;
  if (state->avb_lite) {
    out[0] = 0;
    out[1] = 0;
    memcpy(&out[2], mac, ETH_ADDR_LEN);
    return;
  }
  out[0] = mac[0];
  out[1] = mac[1];
  out[2] = mac[2];
  out[3] = 0xff;
  out[4] = 0xfe;
  out[5] = mac[3];
  out[6] = mac[4];
  out[7] = mac[5];
}

/* Build the TALKER ADVERTISE wire struct from individual fields.
 * Used by both mrp_declare_ entry points; the SM-driven TX flush
 * re-uses these fields verbatim. */
static void mrp_build_talker_info(avb_state_s *state, talker_adv_info_s *info,
                                  const unique_id_t *stream_id,
                                  const eth_addr_t *stream_dest_addr,
                                  const uint8_t *vlan_id,
                                  uint16_t max_frame_size,
                                  uint16_t max_interval_frames, bool class_b) {
  memcpy(info->stream_id, stream_id, UNIQUE_ID_LEN);
  memcpy(info->stream_dest_addr, stream_dest_addr, ETH_ADDR_LEN);
  memcpy(info->vlan_id, vlan_id, 2);
  int tspec_mfs = max_frame_size;
  int_to_octets(&tspec_mfs, info->tspec_max_frame_size, 2);
  int tspec_mfi = max_interval_frames ? max_interval_frames : 1;
  int_to_octets(&tspec_mfi, info->tspec_max_frame_interval, 2);
  /* SR-class mapping: index 0 = Class A (priority 3), index 1 =
   * Class B (priority 2) per §35.2.2.8.2.3 defaults. Caller passes
   * class_b explicitly because matching by VLAN doesn't work when
   * both classes share one. */
  uint16_t mapping_index = class_b ? 1 : 0;
  if (mapping_index >= state->msrp_mappings_count)
    mapping_index = 0;
  info->priority = state->avb_lite ? AVB_LITE_PCP
                                   : state->msrp_mappings[mapping_index].priority;
  info->rank = 1;
  int accumulated_latency = 15000;
  int_to_octets(&accumulated_latency, info->accumulated_latency, 4);
}

/* If the Applicant is already actively declaring (non-observer state),
 * a repeated call is treated as a refresh (Join!), not a fresh New!.
 * Lets the periodic-send loop call mrp_declare_* idempotently without
 * resetting the SM's anxious/quiet cycle. */
static mrp_event_e mrp_declare_event(const mrp_sm_state_t *sm) {
  switch (sm->applicant) {
  case mrp_applicant_vo:
  case mrp_applicant_ao:
  case mrp_applicant_qo:
  case mrp_applicant_lo:
    return mrp_event_new;
  default:
    return mrp_event_join;
  }
}

static int mrp_send_attr(avb_state_s *state, int port, void *attr,
                         int attr_list_len, const char *label,
                         const eth_addr_t *cvu_dest);

/* Transmit an immediate Lv carrying the entry's currently declared
 * value. In MRP the attribute value IS its identity: a mid-life value
 * change (TSpec after SET_STREAM_FORMAT, MAAP dest, class/VID flip)
 * makes the new declaration a different attribute, so downstream
 * keeps the stale registration and treats the new declare as a
 * conflicting second talker for the same stream ID until a LeaveAll
 * cycles it out (observed: listeners stuck AskingFailed until
 * reboot). Deregistering the old value first keeps the stream ID
 * unambiguous. */
static void mrp_tx_talker_value_leave(avb_state_s *state, int port,
                                      msrp_talker_entry_t *e) {
  msrp_talker_message_u msg = e->wire;
  int attr_list_len;
  if (e->attr_type == msrp_attr_type_talker_advertise) {
    msg.header.attr_type = msrp_attr_type_talker_advertise;
    msg.header.attr_len = 25;
    attr_list_len = 30;
    msg.talker.event_data[0] = int_to_3pe(mrp_attr_event_lv, 0, 0);
  } else {
    msg.header.attr_type = msrp_attr_type_talker_failed;
    msg.header.attr_len = 34;
    attr_list_len = 39;
    msg.talker_failed.event_data[0] = int_to_3pe(mrp_attr_event_lv, 0, 0);
  }
  int_to_octets(&attr_list_len, msg.header.attr_list_len, 2);
  msg.header.vechead_leaveall = 0;
  msg.header.vechead_num_vals = 1;
  mrp_send_attr(state, port, &msg, attr_list_len, "talker value leave", NULL);
}

/* IEEE 802.1Q-2022 35.2.2.8: MSRP does not support a change in any
 * FirstValue field for an existing StreamID; a talker that brings the
 * stream back with a different value waits at least two LeaveAllTime
 * periods after withdrawing it, so every device has dropped the old one.
 * Milan v1.3 Table 5.3 says the same for a DA or priority change. The
 * periods are the peer's own, counted as it sends its Talker LeaveAlls:
 * each puts its Registrar for the old value in LV, and nothing declares
 * that value any more, so a LeaveAll and a LeaveTime clear the peer, and
 * the second LeaveAll gives the next hop a period of its own. A peer that
 * sends none leaves the hold-off at MSRP_VALUE_CHANGE_HOLDOFF_US, two of
 * the longest Milan LeaveAll periods (15.5 s) and a LeaveTime. A bridge
 * re-declares a value its upstream talker already waited for, so it keeps
 * only the LeaveTime margin. Observed with 1.5 s: a MOTU switch kept the
 * stereo TSpec of a stream re-declared as 8 channels, forwarded it for
 * minutes and shaped the stream to 36 % of its frames. */
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
#define MSRP_VALUE_CHANGE_HOLDOFF_US (1500 * 1000)
#else
#define MSRP_VALUE_CHANGE_HOLDOFF_US (32 * 1000 * 1000)
#endif
#define MSRP_VALUE_CHANGE_LEAVEALLS 2

/* A changed value that only shrinks the reservation (same stream,
 * destination, VLAN and class, no larger frame or interval count): a
 * bridge that keeps the old FirstValue reserves more than the stream
 * needs and never polices it, so the two-LeaveAll wait buys nothing and
 * the new value goes out after a LeaveTime. Measured on the MOTU: an
 * 8-to-2-channel format change waited 21.6 s for its LeaveAlls. */
static bool mrp_talker_value_shrinks(const talker_adv_info_s *old_info,
                                     const talker_adv_info_s *new_info) {
  talker_adv_info_s old_rest = *old_info, new_rest = *new_info;
  memset(old_rest.tspec_max_frame_size, 0, 4); /* frame size and interval */
  memset(new_rest.tspec_max_frame_size, 0, 4);
  return memcmp(&old_rest, &new_rest, sizeof(old_rest)) == 0 &&
         octets_to_uint(new_info->tspec_max_frame_size, 2) <=
             octets_to_uint(old_info->tspec_max_frame_size, 2) &&
         octets_to_uint(new_info->tspec_max_frame_interval, 2) <=
             octets_to_uint(old_info->tspec_max_frame_interval, 2);
}
#define MSRP_VALUE_SHRINK_HOLDOFF_US (1500 * 1000)

/* True once a changed Talker Advertise may be declared again. */
static bool mrp_value_change_holdoff_over(int port,
                                          const msrp_talker_entry_t *e,
                                          int64_t now_us) {
  if (now_us >= e->redeclare_after_us)
    return true;
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
  (void)port;
  return false;
#else
  return s_talker_leaveall_count[port] - e->holdoff_leaveall_base >=
             MSRP_VALUE_CHANGE_LEAVEALLS &&
         now_us - s_talker_leaveall_us[port] >= MRP_LEAVE_TIMER_US;
#endif
}

/* Reset an entry's SMs so the next declare propagates as New!. */
static void mrp_sm_reset_for_new_value(mrp_sm_state_t *sm) {
  sm->applicant = mrp_applicant_vo;
  sm->registrar = mrp_registrar_mt;
  sm->leave_timer_us = 0;
  sm->pending_tx = mrp_tx_none;
}

/* The Talker Advertise value a declaration would put on the wire for
 * entry e, built first so a mid-life change can be detected against the
 * currently declared one. */
static void mrp_talker_candidate(avb_state_s *state,
                                 const msrp_talker_entry_t *e,
                                 const unique_id_t *stream_id,
                                 const eth_addr_t *stream_dest_addr,
                                 const uint8_t *vlan_id,
                                 uint16_t max_frame_size,
                                 uint16_t max_interval_frames, bool class_b,
                                 msrp_talker_message_u *fresh) {
  memset(fresh, 0, sizeof(*fresh));
  mrp_build_talker_info(state, &fresh->talker.info, stream_id,
                        stream_dest_addr, vlan_id, max_frame_size,
                        max_interval_frames, class_b);
  /* accumulated_latency is owned by mrp_patch_egress_accumulated_latency,
   * which edits the stored entry after every MAP declare. Carrying the
   * stored value into the candidate keeps a latency-only difference from
   * reading as a mid-life value change, without it, every re-registration
   * of a bridged stream withdrew and re-quarantined its own declaration
   * forever, so Wi-Fi-ingress talker advertises never reached the wire. */
  memcpy(fresh->talker.info.accumulated_latency,
         e->wire.talker.info.accumulated_latency,
         sizeof(fresh->talker.info.accumulated_latency));
}

bool mrp_talker_advertise_change_waits(avb_state_s *state, int port,
                                       const unique_id_t *stream_id,
                                       const eth_addr_t *stream_dest_addr,
                                       const uint8_t *vlan_id,
                                       uint16_t max_frame_size,
                                       uint16_t max_interval_frames,
                                       bool class_b) {
  static const eth_addr_t zero_da = {0};
  msrp_talker_entry_t *e =
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_advertise);
  /* A fresh slot carries a zero DA (see mrp_declare_talker_advertise),
   * and a held-off entry already holds its new value. */
  if (e == NULL || e->redeclare_after_us != 0 ||
      memcmp(&e->wire.talker.info.stream_dest_addr, zero_da, ETH_ADDR_LEN) ==
          0)
    return false;
  msrp_talker_message_u fresh;
  mrp_talker_candidate(state, e, stream_id, stream_dest_addr, vlan_id,
                       max_frame_size, max_interval_frames, class_b, &fresh);
  return memcmp(&e->wire.talker.info, &fresh.talker.info,
                sizeof(fresh.talker.info)) != 0 &&
         !mrp_talker_value_shrinks(&e->wire.talker.info, &fresh.talker.info);
}

bool mrp_talker_forget(int port, const unique_id_t *stream_id) {
  msrp_talker_entry_t *entries[2] = {
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_advertise),
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_failed)};
  for (int i = 0; i < 2; i++) {
    if (entries[i] == NULL || mrp_sm_idle(&entries[i]->sm))
      continue;
    /* Say what holds it: once on the bench every retired ID stayed
     * held for minutes, and the grow waited two LeaveAlls instead. */
    static const char *const applicant_names[] = {
        "VO", "VP", "VN", "AN", "AA", "QA", "LA", "AO", "QO", "AP", "QP", "LO"};
    static const char *const registrar_names[] = {"IN", "LV", "MT"};
    const mrp_sm_state_t *sm = &entries[i]->sm;
    const uint8_t *sid = (const uint8_t *)stream_id;
    avbinfo("MSRP: stream %02x%02x%02x%02x%02x%02x%02x%02x still held, %s "
            "registrar %s, applicant %s%s",
            sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6], sid[7],
            i == 0 ? "Talker Advertise" : "Talker Failed",
            registrar_names[sm->registrar], applicant_names[sm->applicant],
            sm->pending_tx != mrp_tx_none ? ", a send pending" : "");
    return false;
  }
  for (int i = 0; i < 2; i++)
    if (entries[i] != NULL)
      memset(entries[i], 0, sizeof(*entries[i]));
  return true;
}

void mrp_talker_drop(int port, const unique_id_t *stream_id) {
  msrp_talker_entry_t *entries[2] = {
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_advertise),
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_failed)};
  for (int i = 0; i < 2; i++)
    if (entries[i] != NULL)
      memset(entries[i], 0, sizeof(*entries[i]));
}

bool mrp_tx_talker_leave_now(avb_state_s *state, int port,
                             const unique_id_t *stream_id) {
  static const eth_addr_t zero_da = {0};
  msrp_talker_entry_t *e =
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_advertise);
  if (e == NULL || !e->locally_originated ||
      memcmp(&e->wire.talker.info.stream_dest_addr, zero_da, ETH_ADDR_LEN) ==
          0)
    return false;
  mrp_tx_talker_value_leave(state, port, e);
  return true;
}

/* Ends entry e's quarantine: its value may go out now. */
static void mrp_talker_end_holdoff(int port, msrp_talker_entry_t *e,
                                   int64_t now_us) {
  avbinfo("MSRP: declaring the changed talker advertise %lld ms after "
          "the withdrawal, %lu Talker LeaveAlls heard",
          (long long)((now_us - e->withdrawn_us) / 1000),
          (unsigned long)(s_talker_leaveall_count[port] -
                          e->holdoff_leaveall_base));
  e->redeclare_after_us = 0;
  e->declare_held = false;
}

void mrp_declare_talker_advertise(avb_state_s *state, int port,
                                  const unique_id_t *stream_id,
                                  const eth_addr_t *stream_dest_addr,
                                  const uint8_t *vlan_id,
                                  uint16_t max_frame_size,
                                  uint16_t max_interval_frames, bool class_b) {
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
  {
    const uint8_t *sid = (const uint8_t *)stream_id;
    avbdebug("MAP declare ADV port=%d stream=%02x%02x%02x%02x%02x%02x%02x%02x",
             port, sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6],
             sid[7]);
  }
#endif
  msrp_talker_entry_t *e = msrp_talker_find_or_insert(
      state, port, stream_id, msrp_attr_type_talker_advertise);
  if (e == NULL)
    return;
  e->locally_originated = true;
  msrp_talker_message_u fresh;
  mrp_talker_candidate(state, e, stream_id, stream_dest_addr, vlan_id,
                       max_frame_size, max_interval_frames, class_b, &fresh);
  mrp_applicant_state_e applicant_before = e->sm.applicant;
  if (state->avb_lite && memcmp(&e->wire.talker.info, &fresh.talker.info,
                                sizeof(fresh.talker.info)) != 0) {
    /* AVB Lite: a changed value, the unicast/multicast mode change of
     * the destination_address in particular, is a new declaration sent
     * with New at once and again JoinTime later; receivers replace the
     * stream's registration with it (profiles/avb_lite.md §6,
     * Declaration content). No withdrawal or quarantine. */
    mrp_sm_reset_for_new_value(&e->sm);
    e->redeclare_after_us = 0;
    e->declare_held = false;
    e->wire = fresh;
    e->lite_next_tx_us = esp_timer_get_time();
  } else if (memcmp(&e->wire.talker.info, &fresh.talker.info,
                    sizeof(fresh.talker.info)) != 0) {
    /* Freshness must be judged by the destination address, not the
     * stream_id: find_or_insert pre-copies the stream_id into a new
     * slot, so a stream_id test mistakes the very first declaration
     * for a mid-life change, emits a withdraw for a half-zeroed value
     * (visible on the wire as garbage attributes) and quarantines the
     * real declaration, which the once-per-transition MAP caller never
     * retries. A registered or declared talker always carries a
     * nonzero DA, a fresh slot never does. */
    static const eth_addr_t zero_da = {0};
    if (memcmp(&e->wire.talker.info.stream_dest_addr, zero_da,
               ETH_ADDR_LEN) != 0) {
      /* Value changed mid-life: deregister the old value (twice, for
       * loss robustness) and quarantine the re-declare until the
       * peer's LeaveTimer (600-1000 ms) has fully torn the old
       * registration down. */
      mrp_tx_talker_value_leave(state, port, e);
      mrp_tx_talker_value_leave(state, port, e);
      bool shrinks = mrp_talker_value_shrinks(&e->wire.talker.info,
                                              &fresh.talker.info);
      int64_t holdoff_us =
          shrinks ? MSRP_VALUE_SHRINK_HOLDOFF_US : MSRP_VALUE_CHANGE_HOLDOFF_US;
      e->withdrawn_us = esp_timer_get_time();
      e->redeclare_after_us = e->withdrawn_us + holdoff_us;
      e->holdoff_leaveall_base = s_talker_leaveall_count[port];
      avbinfo("MSRP: talker advertise value changed, withdrew MaxFrameSize "
              "%u, declaring %u %s",
              (unsigned)octets_to_uint(e->wire.talker.info.tspec_max_frame_size,
                                       2),
              (unsigned)max_frame_size,
              shrinks ? "after a LeaveTime, as the reservation only shrinks"
                      : "once the network has dropped it");
    }
    mrp_sm_reset_for_new_value(&e->sm);
    e->wire = fresh;
  }
  if (e->redeclare_after_us != 0) {
    int64_t now_us = esp_timer_get_time();
    if (!mrp_value_change_holdoff_over(port, e, now_us)) {
      e->declare_held = true;
      return;
    }
    mrp_talker_end_holdoff(port, e, now_us);
  }
  e->wire = fresh;
  mrp_applicant_step(&e->sm, mrp_declare_event(&e->sm));
  mrp_lite_note_local(&e->sm, applicant_before, &e->lite_next_tx_us);
  mrp_port_arm_join_timer(state, port);
}

/* Makes each held declaration on this port whose quarantine is over.
 * Before, only the next declare call ended a quarantine, and a bridge
 * calls again only when the upstream registration changes: its
 * re-declaration toward a station came 2 to 9 s after the withdrawal,
 * the station's Listener stayed Asking Failed until then, and the
 * switch passed the Ready that followed on at its next LeaveAll. */
static bool mrp_talker_release_held(avb_state_s *state, int port,
                                    int64_t now) {
  bool released = false;
  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
    msrp_talker_entry_t *e = &s_msrp_talkers[port][i];
    if (!e->valid || !e->declare_held || e->redeclare_after_us == 0 ||
        !mrp_value_change_holdoff_over(port, e, now))
      continue;
    mrp_talker_end_holdoff(port, e, now);
    mrp_applicant_state_e applicant_before = e->sm.applicant;
    mrp_applicant_step(&e->sm, mrp_declare_event(&e->sm));
    mrp_lite_note_local(&e->sm, applicant_before, &e->lite_next_tx_us);
    released = true;
  }
  if (released)
    mrp_port_arm_join_timer(state, port);
  return released;
}

void mrp_declare_talker_failed(avb_state_s *state, int port,
                               const unique_id_t *stream_id,
                               const eth_addr_t *stream_dest_addr,
                               const uint8_t *vlan_id, uint16_t max_frame_size,
                               uint16_t max_interval_frames,
                               uint8_t failure_code, bool class_b,
                               const uint8_t *src_bridge_id) {
  msrp_talker_entry_t *e =
      msrp_talker_find_or_insert(state, port, stream_id,
                                 msrp_attr_type_talker_failed);
  if (e == NULL)
    return;
  e->locally_originated = true;
  mrp_applicant_state_e applicant_before = e->sm.applicant;
  memset(&e->wire, 0, sizeof(e->wire));
  mrp_build_talker_info(state, &e->wire.talker_failed.info, stream_id,
                        stream_dest_addr, vlan_id, max_frame_size,
                        max_interval_frames, class_b);
  e->wire.talker_failed.failure_code = failure_code;
  /* §35.2.2.8.5 failure_bridge_id: 8-byte EUI-64 of the bridge that
   * originally detected the failure. On propagation through a
   * cascade of bridges, the field must preserve the upstream's
   * identity, not be overwritten by each transit bridge — otherwise
   * the listener loses sight of which hop refused admission. The
   * caller passes the upstream's id when propagating (bridge MAP);
   * passes NULL when *this* node is the origin (endpoint or this
   * bridge's own admission refusal). EUI-64 from MAC per 802.1AS
   * §8.5.2.2: insert 0xff:0xfe between bytes 3 and 4. */
  if (src_bridge_id != NULL) {
    memcpy(e->wire.talker_failed.failure_bridge_id, src_bridge_id, 8);
  } else {
    mrp_own_failure_bridge_id(state, e->wire.talker_failed.failure_bridge_id);
  }
  mrp_applicant_step(&e->sm, mrp_declare_event(&e->sm));
  mrp_lite_note_local(&e->sm, applicant_before, &e->lite_next_tx_us);
  mrp_port_arm_join_timer(state, port);
}

void mrp_declare_listener(avb_state_s *state, int port,
                          const unique_id_t *stream_id,
                          msrp_listener_event_t decl) {
  msrp_listener_entry_t *e = msrp_listener_find_or_insert(port, stream_id);
  if (e == NULL)
    return;
  mrp_applicant_state_e applicant_before = e->sm.applicant;
  bool decl_changed = e->decl_event != decl;
  e->decl_event = decl;
  /* A changed declaration type goes out as New. A bridge is to treat the
   * change as a withdrawal and a new declaration (802.1Q §35.2.6), but
   * the MOTU passes a Join carrying a new type on only at its next
   * LeaveAll, up to 10 s later, while it passes a New at once. */
  mrp_event_e event = mrp_declare_event(&e->sm);
  if (!state->avb_lite && decl_changed && event == mrp_event_join)
    event = mrp_event_new;
  mrp_applicant_step(&e->sm, event);
  /* AVB Lite: a changed declaration type goes out at once and again
   * JoinTime later, Join from a quiet or anxious Applicant would not
   * send it until the next 10 to 15 s redeclaration. */
  if (state->avb_lite && decl_changed &&
      (e->sm.applicant == mrp_applicant_qa ||
       e->sm.applicant == mrp_applicant_aa ||
       e->sm.applicant == mrp_applicant_ap ||
       e->sm.applicant == mrp_applicant_qp)) {
    e->sm.applicant = mrp_applicant_vp;
    applicant_before = mrp_applicant_qa;
  } else if (state->avb_lite && decl_changed &&
             e->sm.applicant == mrp_applicant_an) {
    /* One New went out with the old type: send the new one twice. */
    e->sm.applicant = mrp_applicant_vn;
    e->lite_next_tx_us = esp_timer_get_time();
  }
  mrp_lite_note_local(&e->sm, applicant_before, &e->lite_next_tx_us);
  mrp_port_arm_join_timer(state, port);
}

void mrp_declare_domain(avb_state_s *state, int port, uint8_t sr_class_id,
                        uint8_t sr_class_priority,
                        const uint8_t *sr_class_vid) {
  msrp_domain_entry_t *e = msrp_domain_find_or_insert(port, sr_class_id);
  if (e == NULL)
    return;
  e->wire.sr_class_id = sr_class_id;
  e->wire.sr_class_priority = sr_class_priority;
  memcpy(e->wire.sr_class_vid, sr_class_vid, 2);
  mrp_applicant_step(&e->sm, mrp_declare_event(&e->sm));
  mrp_port_arm_join_timer(state, port);
}

/* Withdraw applies to both TALKER_ADVERTISE and TALKER_FAILED entries
 * for the given stream_id — the caller doesn't need to track which
 * form is currently declared. */
void mrp_withdraw_talker(avb_state_s *state, int port,
                         const unique_id_t *stream_id) {
  bool armed = false;
  msrp_talker_entry_t *e =
      msrp_talker_find(port, stream_id, msrp_attr_type_talker_advertise);
  if (e != NULL) {
    e->declare_held = false;
    mrp_applicant_state_e applicant_before = e->sm.applicant;
    mrp_withdraw_step(&e->sm);
    mrp_lite_note_local(&e->sm, applicant_before, &e->lite_next_tx_us);
    armed = true;
  }
  e = msrp_talker_find(port, stream_id, msrp_attr_type_talker_failed);
  if (e != NULL) {
    mrp_applicant_state_e applicant_before = e->sm.applicant;
    mrp_withdraw_step(&e->sm);
    mrp_lite_note_local(&e->sm, applicant_before, &e->lite_next_tx_us);
    armed = true;
  }
  if (armed)
    mrp_port_arm_join_timer(state, port);
}

void mrp_withdraw_listener(avb_state_s *state, int port,
                           const unique_id_t *stream_id) {
  msrp_listener_entry_t *e = msrp_listener_find(port, stream_id);
  if (e == NULL)
    return;
  mrp_applicant_state_e applicant_before = e->sm.applicant;
  mrp_withdraw_step(&e->sm);
  mrp_lite_note_local(&e->sm, applicant_before, &e->lite_next_tx_us);
  mrp_port_arm_join_timer(state, port);
}

/* ----- §6c  SM-driven TX flush -----
 *
 * Called from mrp_port_tick() when the JoinTimer expires. Walks each
 * attribute table, fires tx! into the Applicant SMs, and emits any
 * resulting pending TX actions as single-attribute MRPDUs. */

/* Forward decl — definition is below in §6, after the periodic
 * declare helpers. */
static int mrp_send_attr(avb_state_s *state, int port, void *attr,
                         int attr_list_len, const char *label,
                         const eth_addr_t *cvu_dest);

/* Resolve an Applicant TX action to a concrete 3pe event value (0..5)
 * given the current Registrar state. sJ → JoinIn (1) if Registrar IN,
 * JoinMt (3) otherwise; sN → New (0); sL → Lv (5). */
static int mrp_resolve_3pe(mrp_tx_action_e action, mrp_registrar_state_e reg) {
  switch (action) {
  case mrp_tx_new:
    return 0; /* New */
  case mrp_tx_join:
    return (reg == mrp_registrar_in) ? 1 : 3; /* JoinIn/JoinMt */
  case mrp_tx_leave:
    return 5; /* Lv */
  default:
    return -1;
  }
}

static void mrp_tx_flush_talker(avb_state_s *state, int port,
                                msrp_talker_entry_t *e, bool leaveall) {
  msrp_talker_message_u msg;
  msg = e->wire;
  int attr_list_len;
  if (e->attr_type == msrp_attr_type_talker_advertise) {
    msg.header.attr_type = msrp_attr_type_talker_advertise;
    msg.header.attr_len = 25;
    attr_list_len = 30;
  } else {
    msg.header.attr_type = msrp_attr_type_talker_failed;
    msg.header.attr_len = 34;
    attr_list_len = 39;
  }
  int_to_octets(&attr_list_len, msg.header.attr_list_len, 2);
  msg.header.vechead_leaveall = leaveall ? 1 : 0;
  msg.header.vechead_num_vals = 1;
  int pe = mrp_resolve_3pe(e->sm.pending_tx, e->sm.registrar);
  if (pe < 0)
    return;
  if (e->attr_type == msrp_attr_type_talker_advertise) {
    msg.talker.event_data[0] = int_to_3pe(pe, 0, 0);
  } else {
    msg.talker_failed.event_data[0] = int_to_3pe(pe, 0, 0);
  }
#ifndef CONFIG_ESP_AVB_ROLE_BRIDGE
  /* What our own Talker Advertise carries when it goes out as New: the
   * declaration a switch registers (Joins repeat the same value). */
  if (e->locally_originated && e->attr_type == msrp_attr_type_talker_advertise &&
      pe == mrp_attr_event_new) {
    const uint8_t *sid = msg.talker.info.stream_id;
    avbinfo("MSRP TX talker advertise New stream %02x%02x%02x%02x%02x%02x%02x%02x "
            "MaxFrameSize %u interval %u",
            sid[0], sid[1], sid[2], sid[3], sid[4], sid[5], sid[6], sid[7],
            (unsigned)octets_to_uint(msg.talker.info.tspec_max_frame_size, 2),
            (unsigned)octets_to_uint(msg.talker.info.tspec_max_frame_interval,
                                     2));
  }
#endif
  mrp_send_attr(state, port, &msg, attr_list_len,
                (e->attr_type == msrp_attr_type_talker_advertise)
                    ? "talker advertise"
                    : "talker failed",
                NULL);
}

static void mrp_tx_flush_listener(avb_state_s *state, int port,
                                  msrp_listener_entry_t *e, bool leaveall) {
  msrp_listener_message_s msg;
  msg = e->wire;
  msg.header.attr_type = msrp_attr_type_listener;
  msg.header.attr_len = 8; /* sizeof(stream_id) */
  int attr_list_len = 14;
  int_to_octets(&attr_list_len, msg.header.attr_list_len, 2);
  msg.header.vechead_leaveall = leaveall ? 1 : 0;
  msg.header.vechead_num_vals = 1;
  int pe = mrp_resolve_3pe(e->sm.pending_tx, e->sm.registrar);
  if (pe < 0)
    return;
  /* event_decl_data[0]: 3pe event in the .event byte; the 4pe
   * listener declaration is packed into .declaration of slot 1. */
  msg.event_decl_data[0].event = int_to_3pe(pe, 0, 0);
  msg.event_decl_data[1].declaration.event1 = e->decl_event;
  msg.event_decl_data[1].declaration.event2 = 0;
  msg.event_decl_data[1].declaration.event3 = 0;
  msg.event_decl_data[1].declaration.event4 = 0;
  /* AVB Lite (avb_lite.md §6 item 2): listener declarations go
   * unicast to the talker that declared the stream, learned from the
   * src MAC of its registered TALKER attribute. Broadcast fallback
   * when no talker registration exists yet (declaring AskingFailed
   * before the first advertise is heard) or on the plain-MSRP path
   * (cvu_dest is ignored outside AVB Lite). */
  const eth_addr_t *dest = NULL;
  static const uint8_t zero_mac[ETH_ADDR_LEN] = {0};
  msrp_talker_entry_t *t = msrp_talker_find(
      port, (const unique_id_t *)&e->wire.stream_id,
      msrp_attr_type_talker_advertise);
  if (t == NULL || memcmp(t->src_mac, zero_mac, ETH_ADDR_LEN) == 0) {
    t = msrp_talker_find(port, (const unique_id_t *)&e->wire.stream_id,
                         msrp_attr_type_talker_failed);
  }
  if (t != NULL && memcmp(t->src_mac, zero_mac, ETH_ADDR_LEN) != 0) {
    dest = (const eth_addr_t *)&t->src_mac;
  }
  mrp_send_attr(state, port, &msg, attr_list_len, "listener", dest);
}

static void mrp_tx_flush_domain(avb_state_s *state, int port,
                                msrp_domain_entry_t *e, bool leaveall) {
  msrp_domain_message_s msg;
  msg = e->wire;
  msg.header.attr_type = msrp_attr_type_domain;
  msg.header.attr_len = 4; /* class_id + priority + vid */
  int attr_list_len = 9;
  int_to_octets(&attr_list_len, msg.header.attr_list_len, 2);
  msg.header.vechead_leaveall = leaveall ? 1 : 0;
  msg.header.vechead_num_vals = 1;
  int pe = mrp_resolve_3pe(e->sm.pending_tx, e->sm.registrar);
  if (pe < 0)
    return;
  msg.attr_event[0] = int_to_3pe(pe, 0, 0);
  mrp_send_attr(state, port, &msg, attr_list_len, "domain", NULL);
}

/* MVRP per-port flush, defined in §7. Iterates s_mvrp_vlans[port]
 * and emits any MVRP attribute SMs with pending TX. */
static void mrp_tx_flush_mvrp(avb_state_s *state, int port, bool leaveall,
                              mrp_event_e tx_ev);

/* Walks all per-attribute SMs on this port, fires tx! to drive them
 * through Applicant transitions, and emits PDUs for those that
 * resolve to a non-none TX action. */
void mrp_tx_flush_port(avb_state_s *state, int port) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return;
  avb_port_s *p = &state->port[port];
  mrp_event_e tx_ev =
      p->mrp_leaveall_tx_pending ? mrp_event_tx_la : mrp_event_tx;
  bool leaveall = p->mrp_leaveall_tx_pending;
  /* AVB Lite sends talker and listener declarations from mrp_lite_flush. */
  bool lite = state->avb_lite;
  /* Each declaration goes out in its own MRPDU, and a receiver applies
   * a LeaveAll to every attribute of its type, so only the first MRPDU
   * of each type may carry it. Repeating it on every MRPDU put the
   * type's earlier declarations back into leaving with each one, and a
   * peer whose LeaveTimer expired before the next periodic declaration
   * deregistered all but the last (observed: a switch withdrawing every
   * talker it learned through the bridge, and with them the listeners,
   * every few LeaveAll cycles). Bit n is attribute type n. */
  uint8_t leaveall_types = leaveall ? 0xFF : 0;

  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE && !lite; i++) {
    msrp_talker_entry_t *e = &s_msrp_talkers[port][i];
    if (!e->valid)
      continue;
    mrp_applicant_step(&e->sm, tx_ev);
    if (e->sm.pending_tx != mrp_tx_none) {
      uint8_t type_bit = (uint8_t)(1u << e->attr_type);
      mrp_tx_flush_talker(state, port, e, (leaveall_types & type_bit) != 0);
      leaveall_types &= (uint8_t)~type_bit;
      e->sm.pending_tx = mrp_tx_none;
    }
  }
  for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE && !lite; i++) {
    msrp_listener_entry_t *e = &s_msrp_listeners[port][i];
    if (!e->valid)
      continue;
    mrp_applicant_step(&e->sm, tx_ev);
    if (e->sm.pending_tx != mrp_tx_none) {
      uint8_t type_bit = (uint8_t)(1u << msrp_attr_type_listener);
      mrp_tx_flush_listener(state, port, e, (leaveall_types & type_bit) != 0);
      leaveall_types &= (uint8_t)~type_bit;
      e->sm.pending_tx = mrp_tx_none;
    }
  }
  for (int i = 0; i < MSRP_DOMAIN_TABLE_SIZE; i++) {
    msrp_domain_entry_t *e = &s_msrp_domains[port][i];
    if (!e->valid)
      continue;
    mrp_applicant_step(&e->sm, tx_ev);
    if (e->sm.pending_tx != mrp_tx_none) {
      uint8_t type_bit = (uint8_t)(1u << msrp_attr_type_domain);
      mrp_tx_flush_domain(state, port, e, (leaveall_types & type_bit) != 0);
      leaveall_types &= (uint8_t)~type_bit;
      e->sm.pending_tx = mrp_tx_none;
    }
  }

  /* MVRP attributes share the same per-port LeaveAll flag — the
   * fan-out happens inside mrp_tx_flush_mvrp using the same tx_ev. */
  mrp_tx_flush_mvrp(state, port, leaveall, tx_ev);

  p->mrp_leaveall_tx_pending = false;
}

/* ----- §6d  AVB Lite declaration timing and listener refusals -----
 *
 * CVU SRP keeps MRP's timers between endpoints (profiles/avb_lite.md
 * §6, Declaration timing): a new or changed declaration goes out at
 * once and again JoinTime later, every declaration is sent again twice
 * each time the 10 to 15 s LeaveAll timer expires, a withdrawal goes
 * out once with Lv, and a registration not refreshed within 16 s ages
 * out. Each entry keeps its own next send time, so the two sends of a
 * pair stay JoinTime apart whatever else changes.
 *
 * A talker refuses one listener with a Talker Failed sent to that
 * listener alone (§6 item 10) while its broadcast declaration stays
 * Talker Advertise. Those unicast declarations live in their own
 * table, keyed by stream and listener MAC address. */
#define MRP_LITE_JOIN_TIME_US (200 * 1000)
#define MSRP_LITE_REFUSAL_TABLE_SIZE                                           \
  (AVB_MAX_NUM_OUTPUT_STREAMS * AVB_MAX_NUM_CONNECTED_LISTENERS)

typedef struct {
  bool valid;
  eth_addr_t listener_mac;
  msrp_talker_message_u wire; /* Talker Failed form */
  mrp_sm_state_t sm;
  int64_t lite_next_tx_us;
} msrp_lite_refusal_entry_t;

static msrp_lite_refusal_entry_t s_lite_refusals[MSRP_LITE_REFUSAL_TABLE_SIZE];

/* Applicant states that hold an active local declaration. */
static bool mrp_applicant_declaring(mrp_applicant_state_e applicant) {
  switch (applicant) {
  case mrp_applicant_vn:
  case mrp_applicant_an:
  case mrp_applicant_aa:
  case mrp_applicant_qa:
  case mrp_applicant_vp:
  case mrp_applicant_ap:
  case mrp_applicant_qp:
    return true;
  default:
    return false;
  }
}

/* Fire tx! on an entry whose send is due. Returns true when the
 * Applicant produced a send. */
static bool mrp_lite_entry_due(mrp_sm_state_t *sm, int64_t *next_tx_us,
                               int64_t now) {
  if (!mrp_applicant_will_send(sm->applicant) || now < *next_tx_us)
    return false;
  mrp_applicant_step(sm, mrp_event_tx);
  *next_tx_us = now + MRP_LITE_JOIN_TIME_US;
  return sm->pending_tx != mrp_tx_none;
}

static void mrp_tx_flush_refusal(avb_state_s *state, int port,
                                 msrp_lite_refusal_entry_t *refusal) {
  msrp_talker_message_u msg = refusal->wire;
  msg.header.attr_type = msrp_attr_type_talker_failed;
  msg.header.attr_len = 34;
  int attr_list_len = 39;
  int_to_octets(&attr_list_len, msg.header.attr_list_len, 2);
  msg.header.vechead_leaveall = 0;
  msg.header.vechead_num_vals = 1;
  int pe = mrp_resolve_3pe(refusal->sm.pending_tx, refusal->sm.registrar);
  if (pe < 0)
    return;
  msg.talker_failed.event_data[0] = int_to_3pe(pe, 0, 0);
  mrp_send_attr(state, port, &msg, attr_list_len, "talker refusal",
                (const eth_addr_t *)&refusal->listener_mac);
}

static bool mrp_lite_flush(avb_state_s *state, int port, int64_t now) {
  bool sent = false;
  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
    msrp_talker_entry_t *e = &s_msrp_talkers[port][i];
    if (!e->valid)
      continue;
    if (mrp_lite_entry_due(&e->sm, &e->lite_next_tx_us, now)) {
      mrp_tx_flush_talker(state, port, e, false);
      sent = true;
    }
    e->sm.pending_tx = mrp_tx_none;
  }
  for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE; i++) {
    msrp_listener_entry_t *e = &s_msrp_listeners[port][i];
    if (!e->valid)
      continue;
    if (mrp_lite_entry_due(&e->sm, &e->lite_next_tx_us, now)) {
      mrp_tx_flush_listener(state, port, e, false);
      sent = true;
    }
    e->sm.pending_tx = mrp_tx_none;
  }
  if (port != 0)
    return sent;
  for (int i = 0; i < MSRP_LITE_REFUSAL_TABLE_SIZE; i++) {
    msrp_lite_refusal_entry_t *refusal = &s_lite_refusals[i];
    if (!refusal->valid)
      continue;
    if (mrp_lite_entry_due(&refusal->sm, &refusal->lite_next_tx_us, now)) {
      mrp_tx_flush_refusal(state, port, refusal);
      sent = true;
    }
    refusal->sm.pending_tx = mrp_tx_none;
    /* Withdrawn and its Lv sent: the refusal is gone. */
    if (!mrp_applicant_declaring(refusal->sm.applicant) &&
        refusal->sm.applicant != mrp_applicant_la)
      refusal->valid = false;
  }
  return sent;
}

/* Redeclare every local declaration twice, JoinTime apart, as an MRP
 * participant does after a LeaveAll. Only the Applicant steps: no
 * LeaveAll is sent or received, so registrations stay as they are. */
static void mrp_lite_redeclare_sm(mrp_sm_state_t *sm, int64_t *next_tx_us,
                                  int64_t now) {
  if (!mrp_applicant_declaring(sm->applicant))
    return;
  mrp_applicant_state_e before = sm->applicant;
  mrp_applicant_step(sm, mrp_event_r_la);
  if (sm->applicant != before && mrp_applicant_will_send(sm->applicant))
    *next_tx_us = now;
}

static void mrp_lite_redeclare_all(int port, int64_t now) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return;
  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; i++) {
    msrp_talker_entry_t *e = &s_msrp_talkers[port][i];
    if (e->valid && e->locally_originated)
      mrp_lite_redeclare_sm(&e->sm, &e->lite_next_tx_us, now);
  }
  for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE; i++) {
    msrp_listener_entry_t *e = &s_msrp_listeners[port][i];
    if (e->valid)
      mrp_lite_redeclare_sm(&e->sm, &e->lite_next_tx_us, now);
  }
  if (port != 0)
    return;
  for (int i = 0; i < MSRP_LITE_REFUSAL_TABLE_SIZE; i++) {
    msrp_lite_refusal_entry_t *refusal = &s_lite_refusals[i];
    if (refusal->valid)
      mrp_lite_redeclare_sm(&refusal->sm, &refusal->lite_next_tx_us, now);
  }
}

void mrp_lite_enter(avb_state_s *state, int port) {
  (void)state;
  s_mrp_lite = true;
  /* Declarations made before the fallback went out as MRPDUs; send
   * them again as CVU SRP. */
  mrp_lite_redeclare_all(port, esp_timer_get_time());
}

void mrp_lite_exit(avb_state_s *state) {
  (void)state;
  s_mrp_lite = false;
  /* Refusals belong to the AVB Lite session; gPTP mode has bridges. */
  memset(s_lite_refusals, 0, sizeof(s_lite_refusals));
}

static msrp_lite_refusal_entry_t *
mrp_lite_refusal_find(const unique_id_t *stream_id,
                      const eth_addr_t *listener_mac) {
  for (int i = 0; i < MSRP_LITE_REFUSAL_TABLE_SIZE; i++) {
    msrp_lite_refusal_entry_t *refusal = &s_lite_refusals[i];
    if (refusal->valid &&
        stream_id_eq((const unique_id_t *)&refusal->wire.talker_failed.info
                         .stream_id,
                     stream_id) &&
        memcmp(refusal->listener_mac, listener_mac, ETH_ADDR_LEN) == 0)
      return refusal;
  }
  return NULL;
}

void mrp_lite_sync_refusals(avb_state_s *state, const unique_id_t *stream_id,
                            const eth_addr_t *refused_macs,
                            const uint8_t *failure_codes, int refused_count,
                            const eth_addr_t *declared_da,
                            const uint8_t *vlan_id, uint16_t max_frame_size,
                            uint16_t max_interval_frames, bool class_b) {
  int64_t now = esp_timer_get_time();
  /* Withdraw, with one Lv, every refusal of this stream that is no
   * longer wanted: the talker can serve that listener now, or the
   * listener has gone. */
  for (int i = 0; i < MSRP_LITE_REFUSAL_TABLE_SIZE; i++) {
    msrp_lite_refusal_entry_t *refusal = &s_lite_refusals[i];
    if (!refusal->valid ||
        !stream_id_eq((const unique_id_t *)&refusal->wire.talker_failed.info
                          .stream_id,
                      stream_id))
      continue;
    bool still_refused = false;
    for (int k = 0; k < refused_count; k++) {
      if (memcmp(refusal->listener_mac, refused_macs[k], ETH_ADDR_LEN) == 0) {
        still_refused = true;
        break;
      }
    }
    if (still_refused || !mrp_applicant_declaring(refusal->sm.applicant))
      continue;
    mrp_applicant_state_e before = refusal->sm.applicant;
    mrp_withdraw_step(&refusal->sm);
    mrp_lite_note_local(&refusal->sm, before, &refusal->lite_next_tx_us);
    avbinfo("CVU: talker serves %02x:%02x:%02x:%02x:%02x:%02x again, "
            "refusal withdrawn",
            refusal->listener_mac[0], refusal->listener_mac[1],
            refusal->listener_mac[2], refusal->listener_mac[3],
            refusal->listener_mac[4], refusal->listener_mac[5]);
  }
  for (int k = 0; k < refused_count; k++) {
    msrp_talker_message_u candidate;
    memset(&candidate, 0, sizeof(candidate));
    mrp_build_talker_info(state, &candidate.talker_failed.info, stream_id,
                          declared_da, vlan_id, max_frame_size,
                          max_interval_frames, class_b);
    candidate.talker_failed.failure_code = failure_codes[k];
    mrp_own_failure_bridge_id(state, candidate.talker_failed.failure_bridge_id);
    msrp_lite_refusal_entry_t *refusal =
        mrp_lite_refusal_find(stream_id, &refused_macs[k]);
    if (refusal == NULL) {
      for (int i = 0; i < MSRP_LITE_REFUSAL_TABLE_SIZE; i++) {
        if (!s_lite_refusals[i].valid) {
          refusal = &s_lite_refusals[i];
          break;
        }
      }
      if (refusal == NULL)
        continue; /* table full: the listener keeps hearing Advertise */
      memset(refusal, 0, sizeof(*refusal));
      refusal->valid = true;
      memcpy(refusal->listener_mac, refused_macs[k], ETH_ADDR_LEN);
      refusal->sm.applicant = mrp_applicant_vo;
      refusal->sm.registrar = mrp_registrar_mt;
      refusal->wire = candidate;
      avbwarn("CVU: refusing %02x:%02x:%02x:%02x:%02x:%02x, failure code %u",
              refused_macs[k][0], refused_macs[k][1], refused_macs[k][2],
              refused_macs[k][3], refused_macs[k][4], refused_macs[k][5],
              failure_codes[k]);
    } else if (memcmp(&refusal->wire.talker_failed.info,
                      &candidate.talker_failed.info,
                      sizeof(candidate.talker_failed.info)) != 0 ||
               refusal->wire.talker_failed.failure_code !=
                   candidate.talker_failed.failure_code) {
      /* A changed refusal is a new declaration, as for Advertise. */
      mrp_sm_reset_for_new_value(&refusal->sm);
      refusal->wire = candidate;
    } else if (mrp_applicant_declaring(refusal->sm.applicant)) {
      continue; /* unchanged and still declared */
    }
    mrp_applicant_state_e before = refusal->sm.applicant;
    mrp_applicant_step(&refusal->sm, mrp_declare_event(&refusal->sm));
    if (refusal->sm.applicant != before ||
        refusal->sm.applicant == mrp_applicant_vn)
      refusal->lite_next_tx_us = now;
  }
}

/* SRP class-mapping helpers. SR Class A = mapping index 0 (sr_class_id 6),
 * SR Class B = mapping index 1 (sr_class_id 5). The class_id values
 * match IEEE 802.1Q-2018 Table 35-7. */

static uint16_t avb_msrp_mapping_index_for_class(bool class_b) {
  return class_b ? 1 : 0;
}

static uint8_t avb_msrp_class_id_for_index(uint16_t mapping_index) {
  return mapping_index == 1 ? 5 : 6;
}

static uint16_t avb_msrp_mapping_index_for_class_id(uint8_t class_id) {
  return class_id == 5 ? 1 : 0;
}

/* CIP SFC → sample rate, used by both the AVTP talker (avtp.c) and the
 * MSRP TALKER advertise (this file) for bandwidth calculation.
 * Declared in avb.h so avtp.c can also call it. */
uint32_t cip_sfc_to_sample_rate(uint8_t sfc) {
  switch (sfc) {
  case cip_sfc_sample_rate_32k:
    return 32000;
  case cip_sfc_sample_rate_44_1k:
    return 44100;
  case cip_sfc_sample_rate_48k:
    return 48000;
  case cip_sfc_sample_rate_88_2k:
    return 88200;
  case cip_sfc_sample_rate_96k:
    return 96000;
  case cip_sfc_sample_rate_176_4k:
    return 176400;
  case cip_sfc_sample_rate_192k:
    return 192000;
  default:
    return 48000;
  }
}

/* ===== §7  MVRP application =====
 *
 * VLAN registration per IEEE 802.1Q-2018 §11. MVRP has a single
 * attribute type (vlan_identifier), no per-class semantics, and no
 * admission control — the application layer is dramatically simpler
 * than MSRP. The same generic MRP SMs (§1) drive Applicant/Registrar
 * state per VLAN ID per port; the helpers below mirror the §6
 * pattern for MSRP.
 *
 * Wire layout per §11.2.3.2: one MVRP attribute per PDU in the
 * common case (num_vals=1). MaxNumValues per the spec allows packing
 * multiple VIDs but our peers don't, so we don't either — keeps the
 * encode/decode trivial.
 */

#define MVRP_VLAN_TABLE_SIZE 4 /* small; typical use is 1–2 VLANs */

typedef struct {
  bool valid;
  uint8_t vlan_id[2]; /* big-endian, network order */
  mrp_sm_state_t sm;
} mvrp_vlan_entry_t;

static mvrp_vlan_entry_t s_mvrp_vlans[CONFIG_ESP_AVB_NUM_PORTS]
                                     [MVRP_VLAN_TABLE_SIZE];

/* LeaveTimer dispatch — declared in §1b above mrp_port_tick. The
 * Registrar SM (§1) handles mrp_event_leave_timer (LV → MT)
 * correctly; this loop is what actually delivers the event when
 * the per-Registrar leave_timer_us expires. mrp_sm_step dispatches
 * into both Applicant and Registrar; the Applicant ignores the
 * leave-timer event so the cost of the unconditional dispatch on
 * each entry is small. */
static bool mrp_port_dispatch_leave_timers(avb_state_s *state, int port,
                                           int64_t now) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return false;
  bool fired = false;
  /* LeaveAll starts a leave timer without withdrawing propagated state.
   * Surface expiry so a peer that never refreshes releases its reservation. */
  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; ++i) {
    msrp_talker_entry_t *e = &s_msrp_talkers[port][i];
    if (!e->valid)
      continue;
    if (e->sm.leave_timer_us != 0 && now >= e->sm.leave_timer_us) {
      mrp_registrar_state_e before = e->sm.registrar;
      mrp_sm_step(&e->sm, mrp_event_leave_timer);
      mrp_reg_transition_e tr = mrp_reg_transition(before, e->sm.registrar);
      if (before == mrp_registrar_lv && e->sm.registrar == mrp_registrar_mt)
        tr = mrp_reg_transition_deregister;
      if (tr != mrp_reg_transition_none) {
        mrp_on_talker_registrar_change(state, port, e->attr_type, &e->wire, tr,
                                       NULL);
      }
      fired = true;
    }
  }
/* 1.5 x LeaveAllTime + LeaveTime (profiles/avb_lite.md §6). */
#define MRP_CVU_IDLE_TIMEOUT_US (16 * 1000 * 1000)
  /* AVB Lite staleness (avb_lite.md §6, Declaration timing): with no
   * LeaveAll the registrar only leaves IN on an explicit Lv, so a
   * silently dead peer would pin its registration forever. Expire
   * registrations not refreshed within 16 s, the longest MRP keeps a
   * registration whose declarant fell silent, through the same
   * deregister callbacks a LeaveTimer expiry fires. */
  if (state->avb_lite) {
    for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; ++i) {
      msrp_talker_entry_t *e = &s_msrp_talkers[port][i];
      if (!e->valid || e->sm.registrar != mrp_registrar_in)
        continue;
      if (e->last_refresh_us != 0 &&
          now - e->last_refresh_us > MRP_CVU_IDLE_TIMEOUT_US) {
        e->sm.registrar = mrp_registrar_mt;
        mrp_on_talker_registrar_change(state, port, e->attr_type, &e->wire,
                                       mrp_reg_transition_deregister, NULL);
        fired = true;
      }
    }
    for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE; ++i) {
      msrp_listener_entry_t *e = &s_msrp_listeners[port][i];
      if (!e->valid || e->sm.registrar != mrp_registrar_in)
        continue;
      if (e->last_refresh_us != 0 &&
          now - e->last_refresh_us > MRP_CVU_IDLE_TIMEOUT_US) {
        e->sm.registrar = mrp_registrar_mt;
        mrp_on_listener_registrar_change(state, port, &e->wire,
                                         mrp_reg_transition_deregister,
                                         /*peer_decl_changed=*/true, NULL);
        fired = true;
      }
    }
  }

  for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE; ++i) {
    msrp_listener_entry_t *e = &s_msrp_listeners[port][i];
    if (!e->valid)
      continue;
    if (e->sm.leave_timer_us != 0 && now >= e->sm.leave_timer_us) {
      mrp_registrar_state_e before = e->sm.registrar;
      mrp_sm_step(&e->sm, mrp_event_leave_timer);
      mrp_reg_transition_e tr = mrp_reg_transition(before, e->sm.registrar);
      /* LV→MT expiry is reg_transition_none under the IN-centric edge
       * rule, but it is the only signal that a peer which aged out via
       * LeaveAll (never sent a wire Lv — rebooted, unplugged) is really
       * gone: rLA itself fires no callback. Surface the expiry as a
       * deregister; src_addr NULL tells the endpoint bookkeeping this
       * is "whole registration gone", not one source leaving. */
      if (tr == mrp_reg_transition_none && before == mrp_registrar_lv &&
          e->sm.registrar == mrp_registrar_mt) {
        tr = mrp_reg_transition_deregister;
      }
      if (tr != mrp_reg_transition_none) {
        mrp_on_listener_registrar_change(state, port, &e->wire, tr,
                                         /*peer_decl_changed=*/true, NULL);
      }
      fired = true;
    }
  }
  for (int i = 0; i < MSRP_DOMAIN_TABLE_SIZE; ++i) {
    msrp_domain_entry_t *e = &s_msrp_domains[port][i];
    if (!e->valid)
      continue;
    if (e->sm.leave_timer_us != 0 && now >= e->sm.leave_timer_us) {
      mrp_registrar_state_e before = e->sm.registrar;
      mrp_sm_step(&e->sm, mrp_event_leave_timer);
      mrp_reg_transition_e tr = mrp_reg_transition(before, e->sm.registrar);
      if (tr != mrp_reg_transition_none) {
        mrp_on_domain_registrar_change(state, port, &e->wire, tr);
      }
      fired = true;
    }
  }
  for (int i = 0; i < MVRP_VLAN_TABLE_SIZE; ++i) {
    mvrp_vlan_entry_t *e = &s_mvrp_vlans[port][i];
    if (!e->valid)
      continue;
    if (e->sm.leave_timer_us != 0 && now >= e->sm.leave_timer_us) {
      mrp_sm_step(&e->sm, mrp_event_leave_timer);
      fired = true;
    }
  }
  return fired;
}

/* PeriodicTimer dispatch — drives every valid Applicant through a
 * periodic! event so that Quiet states (QA/QO/QP) re-arm to the
 * matching Anxious state, ensuring re-transmission of attributes
 * on the next JoinTimer expiry. Without this, an Applicant lands in
 * QA on first sJ and stays silent until the next LeaveAll cycle
 * (~10 s), which is longer than the Registrar LeaveTimer (~1 s) on
 * the receiving side — causing peer Registrars to flap. */
static void mrp_port_dispatch_periodic(int port) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return;
  for (int i = 0; i < MSRP_TALKER_TABLE_SIZE; ++i) {
    msrp_talker_entry_t *e = &s_msrp_talkers[port][i];
    if (e->valid)
      mrp_applicant_step(&e->sm, mrp_event_periodic);
  }
  for (int i = 0; i < MSRP_LISTENER_TABLE_SIZE; ++i) {
    msrp_listener_entry_t *e = &s_msrp_listeners[port][i];
    if (e->valid)
      mrp_applicant_step(&e->sm, mrp_event_periodic);
  }
  for (int i = 0; i < MSRP_DOMAIN_TABLE_SIZE; ++i) {
    msrp_domain_entry_t *e = &s_msrp_domains[port][i];
    if (e->valid)
      mrp_applicant_step(&e->sm, mrp_event_periodic);
  }
  for (int i = 0; i < MVRP_VLAN_TABLE_SIZE; ++i) {
    mvrp_vlan_entry_t *e = &s_mvrp_vlans[port][i];
    if (e->valid)
      mrp_applicant_step(&e->sm, mrp_event_periodic);
  }
}

static bool vlan_id_eq(const uint8_t *a, const uint8_t *b) {
  return a[0] == b[0] && a[1] == b[1];
}

static mvrp_vlan_entry_t *mvrp_vlan_find(int port, const uint8_t *vlan_id) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return NULL;
  for (int i = 0; i < MVRP_VLAN_TABLE_SIZE; i++) {
    mvrp_vlan_entry_t *e = &s_mvrp_vlans[port][i];
    if (e->valid && vlan_id_eq(e->vlan_id, vlan_id))
      return e;
  }
  return NULL;
}

static mvrp_vlan_entry_t *mvrp_vlan_find_or_insert(int port,
                                                   const uint8_t *vlan_id) {
  mvrp_vlan_entry_t *e = mvrp_vlan_find(port, vlan_id);
  if (e != NULL)
    return e;
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return NULL;
  for (int i = 0; i < MVRP_VLAN_TABLE_SIZE; i++) {
    mvrp_vlan_entry_t *slot = &s_mvrp_vlans[port][i];
    if (!slot->valid) {
      memset(slot, 0, sizeof(*slot));
      slot->valid = true;
      memcpy(slot->vlan_id, vlan_id, 2);
      slot->sm.applicant = mrp_applicant_vo;
      slot->sm.registrar = mrp_registrar_mt;
      slot->sm.pending_tx = mrp_tx_none;
      return slot;
    }
  }
  return NULL; /* table full */
}

/* Dispatch rLA to every MVRP SM on this port. Called when a received
 * MVRP MRPDU carries the LeaveAll bit. */
static void mvrp_dispatch_leaveall(int port) {
  for (int i = 0; i < MVRP_VLAN_TABLE_SIZE; i++) {
    if (s_mvrp_vlans[port][i].valid) {
      mrp_sm_step(&s_mvrp_vlans[port][i].sm, mrp_event_r_la);
    }
  }
}

/* MAP transition callback for MVRP — parallel to mrp_on_talker_/
 * listener/domain_registrar_change in §6a. Fires only on Registrar
 * register/deregister edges. Bridge mode re-declares VLAN membership
 * on every other bridged port so a peer's VLAN registration on one
 * port flows out the other ports as well. No admission gate — MVRP
 * has no per-class semantics. */
static void mrp_on_vlan_registrar_change(avb_state_s *state, int port,
                                         const uint8_t *vlan_id,
                                         mrp_reg_transition_e tr) {
#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE
  if (state->port[port].type != avb_port_type_bridged)
    return;
  for (int y = 0; y < CONFIG_ESP_AVB_NUM_PORTS; y++) {
    if (y == port)
      continue;
    if (state->port[y].type != avb_port_type_bridged)
      continue;
    if (tr == mrp_reg_transition_register) {
      mrp_declare_vlan(state, y, vlan_id);
    } else {
      mrp_withdraw_vlan(state, y, vlan_id);
    }
  }
#else
  (void)state;
  (void)port;
  (void)vlan_id;
  (void)tr;
#endif
}

/* Single MVRP RX entry point. The wire struct carries one vlan_id
 * slot, so each PDU is one attribute (num_vals=1). The Registrar
 * transition is computed across mrp_sm_step so the MAP callback
 * fires only on register/deregister edges. */
void mrp_rx_mvrp(avb_state_s *state, int port, mvrp_vlan_id_message_s *msg,
                 size_t length, eth_addr_t *src_addr) {
  (void)length;
  (void)src_addr;
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return;
  if (msg->header.attr_type != mvrp_attr_type_vlan_identifier)
    return;

  /* Arm the JoinTimer as mrp_rx_msrp does. Left to the next 500 ms VLAN
   * re-declare, the answer could take ~700 ms: past the 600 ms minimum
   * LeaveTime, and close to a peer's 800 ms one. */
  if (msg->header.vechead_leaveall) {
    mvrp_dispatch_leaveall(port);
    mrp_port_arm_join_timer(state, port);
  }

  mvrp_vlan_entry_t *e = mvrp_vlan_find_or_insert(port, msg->vlan_id);
  if (e == NULL)
    return;

  int e1, e2, e3;
  three_pe_to_int(msg->attr_event[0], &e1, &e2, &e3);
  mrp_registrar_state_e before = e->sm.registrar;
  mrp_sm_step(&e->sm, mrp_3pe_to_event(e1));
  mrp_reg_transition_e tr = mrp_reg_transition(before, e->sm.registrar);
  if (tr != mrp_reg_transition_none) {
    mrp_on_vlan_registrar_change(state, port, msg->vlan_id, tr);
  }
}

/* SM-driven origination. Idempotent — repeat calls keep the
 * Applicant alive (Join!), first call seeds it (New!). */
void mrp_declare_vlan(avb_state_s *state, int port, const uint8_t *vlan_id) {
  if (port < 0 || port >= CONFIG_ESP_AVB_NUM_PORTS)
    return;
  mvrp_vlan_entry_t *e = mvrp_vlan_find_or_insert(port, vlan_id);
  if (e == NULL)
    return;
  mrp_applicant_step(&e->sm, mrp_declare_event(&e->sm));
  mrp_port_arm_join_timer(state, port);
}

void mrp_withdraw_vlan(avb_state_s *state, int port, const uint8_t *vlan_id) {
  mvrp_vlan_entry_t *e = mvrp_vlan_find(port, vlan_id);
  if (e == NULL)
    return;
  mrp_applicant_step(&e->sm, mrp_event_lv);
  mrp_port_arm_join_timer(state, port);
}

/* Per-attribute TX builder: emit one MVRP MRPDU for one VLAN entry.
 * MVRP PDUs only carry one attribute type so each entry maps 1:1 to
 * its own frame on the wire. */
static void mvrp_tx_emit(avb_state_s *state, int port, mvrp_vlan_entry_t *e,
                         bool leaveall) {
  mvrp_vlan_id_message_s msg;
  memset(&msg, 0, sizeof(msg));
  msg.protocol_ver = 0;
  msg.header.attr_type = mvrp_attr_type_vlan_identifier;
  msg.header.attr_len = 2;
  msg.header.vechead_leaveall = leaveall ? 1 : 0;
  msg.header.vechead_num_vals = 1;
  memcpy(msg.vlan_id, e->vlan_id, 2);
  int pe = mrp_resolve_3pe(e->sm.pending_tx, e->sm.registrar);
  if (pe < 0)
    return;
  msg.attr_event[0] = int_to_3pe(pe, 0, 0);
  /* MVRP MRPDU size: protocol_ver(1) + header(4) + vlan_id(2) +
   * attr_event(1) + end-mark-list(2) + end-mark-msg(2) = 12. */
  struct timespec ts;
  (void)avb_net_send_on(state, port, ethertype_mvrp, &msg, 12, &ts);
}

/* Per-port MVRP flush, called from mrp_tx_flush_port (§6c). */
static void mrp_tx_flush_mvrp(avb_state_s *state, int port, bool leaveall,
                              mrp_event_e tx_ev) {
  for (int i = 0; i < MVRP_VLAN_TABLE_SIZE; i++) {
    mvrp_vlan_entry_t *e = &s_mvrp_vlans[port][i];
    if (!e->valid)
      continue;
    mrp_applicant_step(&e->sm, tx_ev);
    if (e->sm.pending_tx != mrp_tx_none) {
      /* One VLAN per MRPDU: only the first may carry the LeaveAll, as
       * in mrp_tx_flush_port. */
      mvrp_tx_emit(state, port, e, leaveall);
      leaveall = false;
      e->sm.pending_tx = mrp_tx_none;
    }
  }
}

/* Compute the MSRP TSpec MaxFrameSize for an output stream based on its
 * current stream_format. Per IEEE 802.1Qat, MaxFrameSize is the L2 frame
 * length excluding FCS: ETH header + VLAN tag + AVTP header + payload. */
uint16_t avb_compute_tspec_max_frame_size(avb_state_s *state, uint16_t index) {
  avtp_stream_format_s *fmt = &state->output_streams[index].stream_format;
#if CONFIG_ESP_AVB_VIDEO
  /* Compressed video: fixed per format (avtp_cvf_tspec). */
  if (fmt->cvf.subtype == avtp_subtype_cvf) {
    uint16_t max_frame_size, max_interval_frames;
    avtp_cvf_tspec(&fmt->cvf, &max_frame_size, &max_interval_frames);
    return max_frame_size;
  }
#endif
  bool class_b = state->output_streams[index].stream_info_flags.class_b;
  int interval_us = class_b ? 250 : 125;
  int channels, bytes_per_sample, sample_rate, avtp_hdr;
  uint8_t subtype = fmt->aaf_pcm.subtype;
  /* MaxFrameSize is the AVTPDU alone: IEEE 802.1Q-2022 35.2.2.8.4
   * excludes the media framing (preamble, header, tag, FCS, interframe
   * gap), which readers add as 42 octets per frame. */
  if (subtype == avtp_subtype_crf) {
    /* CRF: AVTP CRF header + 6 64-bit timestamps (Milan 300 ts/s
     * cadence, see avb_crf_format_for_rate). */
    return (uint16_t)(20 + AVB_CRF_TS_PER_PDU * 8);
  }
  if (subtype == avtp_subtype_61883) {
    channels = fmt->am824.dbs;
    bytes_per_sample = 4; /* AM824 always carries 32-bit quadlets */
    sample_rate = cip_sfc_to_sample_rate(fmt->am824.fdf_sfc);
    avtp_hdr = 24 + 8; /* AVTP common + CIP header */
  } else {
    channels =
        (fmt->aaf_pcm.chan_per_frame_h << 2) | fmt->aaf_pcm.chan_per_frame;
    int bit_depth = fmt->aaf_pcm.bit_depth;
    bytes_per_sample = (bit_depth == 24) ? 4 : (bit_depth / 8);
    sample_rate = aaf_code_to_sample_rate(fmt->aaf_pcm.sample_rate);
    avtp_hdr = 24;
  }
  if (channels <= 0 || sample_rate <= 0)
    return 0;
  /* AAF frames carry the format's samples; AM824 one class interval's,
   * rounded up: at 44.1 kHz a Class A frame alternates 5 and 6 data
   * blocks, and a reservation sized for 5 had the switch police away
   * 6 % of the stream. */
  int intervals_per_second = 1000000 / interval_us;
  int samples_per_packet =
      (sample_rate + intervals_per_second - 1) / intervals_per_second;
  if (subtype != avtp_subtype_61883) {
    int format_spf = (fmt->aaf_pcm.samples_per_frame_h << 4) |
                     fmt->aaf_pcm.samples_per_frame;
    if (format_spf > 0)
      samples_per_packet = format_spf;
  }
  int payload = samples_per_packet * channels * bytes_per_sample;
  return (uint16_t)(avtp_hdr + payload);
}

/* MSRP TSpec MaxIntervalFrames for an output stream: the frames its format
 * sends each interval of its class, two for Milan's cadence in Class B. */
uint16_t avb_compute_tspec_max_interval_frames(avb_state_s *state,
                                               uint16_t index) {
  avtp_stream_format_s *fmt = &state->output_streams[index].stream_format;
#if CONFIG_ESP_AVB_VIDEO
  /* Compressed video: fixed per format, never doubled as below. */
  if (fmt->cvf.subtype == avtp_subtype_cvf) {
    uint16_t max_frame_size, max_interval_frames;
    avtp_cvf_tspec(&fmt->cvf, &max_frame_size, &max_interval_frames);
    return max_interval_frames;
  }
#endif
  uint32_t frames = 1;
  if (fmt->aaf_pcm.subtype == avtp_subtype_aaf) {
    uint32_t sample_rate = aaf_code_to_sample_rate(fmt->aaf_pcm.sample_rate);
    uint32_t format_spf = (fmt->aaf_pcm.samples_per_frame_h << 4) |
                          fmt->aaf_pcm.samples_per_frame;
    if (sample_rate != 0 && format_spf != 0) {
      uint32_t interval_us =
          state->output_streams[index].stream_info_flags.class_b ? 250 : 125;
      uint32_t class_samples = sample_rate * interval_us / 1000000;
      frames = (class_samples + format_spf - 1) / format_spf;
      if (frames == 0)
        frames = 1;
    }
  }
  /* A wireless talker's frames reach the wire in bursts after the Wi-Fi
   * hop. Reserved at exactly its rate, a burst never drains from the
   * bridge's pacer or a downstream shaper; reserving twice the rate
   * lets each queue catch up. A wired talker that can fail over takes
   * the same hop with its Class B streams (Class A stays wired): at its
   * wired rate the bridge's pacer held a standing 16 ms queue on Wi-Fi.
   * It reserves twice on both paths: doubled only on Wi-Fi, the changed
   * TSpec was reserved afresh at each failover and stopped the stream
   * 1.6 s longer. */
#if defined(CONFIG_ESP_AVB_ROLE_ENDPOINT_WIRELESS)
  frames *= 2;
#elif defined(CONFIG_ESP_AVB_WIFI_FAILOVER)
  if (state->output_streams[index].stream_info_flags.class_b)
    frames *= 2;
#endif
  return (uint16_t)frames;
}

static int mrp_send_attr(avb_state_s *state, int port, void *attr,
                         int attr_list_len, const char *label,
                         const eth_addr_t *cvu_dest) {
  /* attr_list_len includes the 2-byte EndMark. Copy only the real
   * attribute bytes from the caller's struct; the EndMark must come
   * from the zeroed msgbuf. Copying it from the struct transmits
   * whatever the last RX memcpy left in the trailing event slots —
   * a non-zero EndMark parses downstream as a second vector with an
   * all-zero FirstValue (e.g. a Listener declaration for stream 0),
   * which poisons the bridge's attribute table. */
  size_t attr_size = 4 + attr_list_len - 2; /* hdr + list w/o EndMark */
  struct timespec ts;
  int ret;

#ifdef CONFIG_ESP_AVB_ATDECC
  if (state->avb_lite) {
    /* CVU SRP (avb_lite.md §6) defines only talker and listener
     * messages; Domain declarations are meaningless without an
     * SRP-aware bridge, so drop them instead of spamming the peer. */
    if (((msrp_attr_header_s *)attr)->attr_type == msrp_attr_type_domain) {
      return OK;
    }
    return avb_send_cvu_srp_attr(state, attr, attr_list_len, label, cvu_dest);
  }
#endif

  msrp_msgbuf_s msrp_msg;
  memset(&msrp_msg, 0, sizeof(msrp_msg));
  msrp_msg.protocol_ver = 0;
  memcpy(msrp_msg.messages_raw, attr, attr_size);
  uint16_t msg_len = 5 + attr_list_len + 2; // header + attr_list_len + end mark

  /* Route to the named port's egress so bridge MAP re-declarations land on
   * the correct port (port 0 = Ethernet, port 1 = Wi-Fi AP). Endpoints have
   * only port 0 so the behavior matches avb_net_send. */
  ret = avb_net_send_on(state, port, ethertype_msrp, &msrp_msg, msg_len, &ts);
  if (ret < 0) {
    avberr("send MSRP %s failed: %d", label, errno);
  }
  return ret;
}

/* MAAP timing constants (IEEE 1722-2016 Annex B) */
#define MAAP_PROBE_RETRANSMITS 3
#define MAAP_PROBE_INTERVAL_BASE_MS 500
#define MAAP_PROBE_INTERVAL_VAR_MS 100
#define MAAP_ANNOUNCE_INTERVAL_BASE_MS 30000
#define MAAP_ANNOUNCE_INTERVAL_VAR_MS 2000
/* MAAP dynamic allocation pool: 91:E0:F0:00:00:00 to 91:E0:F0:00:FD:FF */
#define MAAP_POOL_SIZE 0xFE00
/* Distance between the addresses of one stream's ID generations. */
#define MAAP_GENERATION_STRIDE 0x1000u

/* Generate a deterministic address within the MAAP pool from the device
 * MAC. Deterministic across boots is important: switches cache per-
 * stream_id MSRP state, and if our picked Stream DA changed each boot,
 * the switch's stale registration would block forwarding for the new
 * address. MAAP PROBE still resolves cross-device conflicts if two
 * devices happen to hash to the same slot. */
static void maap_generate_addr(avb_state_s *state, eth_addr_t *addr,
                               int stream_index) {
  uint32_t seed =
      state->port[0].internal_mac_addr[2] ^ state->port[0].internal_mac_addr[3];
  seed = (seed << 8) | state->port[0].internal_mac_addr[4];
  seed = (seed << 8) | state->port[0].internal_mac_addr[5];
  seed += stream_index;
  /* Escape stride after a defended/conflicted probe. The MAC-derived
   * base slot's low byte is mac[5] + stream_index, so devices with
   * sequential MACs land on adjacent slots and one device's stream 1
   * collides with its neighbor's stream 0. 0x0101 moves both address
   * bytes per retry; the chain stays deterministic per boot (same
   * neighbors defending → same final address), which keeps switch-
   * cached MSRP state valid across reboots. */
  seed += (uint32_t)state->maap[stream_index].reselect_count * 0x0101u;
  /* Each stream ID generation has its own address. A stream that moved
   * to a new ID on a grown reservation kept the old ID's address, and a
   * bridge still holding the old ID's registration failed the new one
   * with "destination address in use" (code 5), which some switches
   * never clear. Generation 0 keeps the address it always had. */
  seed += (uint32_t)state->output_streams[stream_index].stream_id_gen *
          MAAP_GENERATION_STRIDE;
  uint16_t offset = seed % MAAP_POOL_SIZE;
  uint8_t *a = (uint8_t *)addr;
  a[0] = 0x91;
  a[1] = 0xe0;
  a[2] = 0xf0;
  a[3] = 0x00;
  a[4] = (offset >> 8) & 0xFF;
  a[5] = offset & 0xFF;
}

/* Get a random timer jitter value */
static int64_t maap_jitter_us(int base_ms, int var_ms) {
  uint32_t r = (uint32_t)esp_timer_get_time();
  int jitter = (r % (var_ms + 1));
  return (int64_t)(base_ms + jitter) * 1000;
}

/* Check if two single-address ranges conflict */
static bool maap_addr_conflicts(eth_addr_t *a, eth_addr_t *b) {
  return memcmp(a, b, ETH_ADDR_LEN) == 0;
}

/* Send a MAAP message */
int avb_send_maap_msg(avb_state_s *state, maap_msg_type_t msg_type,
                      eth_addr_t *req_addr, uint16_t req_count,
                      eth_addr_t *confl_addr, uint16_t confl_count) {
  maap_message_s msg;
  struct timespec ts;
  memset(&msg, 0, sizeof(msg));

  msg.subtype = avtp_subtype_maap;
  msg.msg_type = msg_type;
  msg.sv = 0;
  msg.version = 0;
  msg.maap_version = 1;
  msg.control_data_len = 16;
  memcpy(msg.req_start_addr, req_addr, ETH_ADDR_LEN);
  int_to_octets(&req_count, msg.req_count, 2);
  if (confl_addr)
    memcpy(msg.confl_start_addr, confl_addr, ETH_ADDR_LEN);
  if (confl_count > 0)
    int_to_octets(&confl_count, msg.confl_count, 2);

  int ret = avb_net_send(state, ethertype_avtp, &msg, sizeof(msg), &ts);
  if (ret < 0) {
    avberr("send MAAP %s failed: %d",
           msg_type == maap_msg_type_probe      ? "probe"
           : msg_type == maap_msg_type_defend   ? "defend"
           : msg_type == maap_msg_type_announce ? "announce"
                                                : "unknown",
           errno);
  }
  return ret;
}

/* Initialize MAAP state for all output streams */
void avb_maap_init(avb_state_s *state) {
  for (int i = 0; i < state->num_output_streams; i++) {
    maap_stream_state_s *m = &state->maap[i];
    m->state = maap_state_initial;
    m->acquired = false;
    m->hold_declaration = false;
    maap_generate_addr(state, &m->acquired_addr, i);
    m->probe_count = MAAP_PROBE_RETRANSMITS;
    m->timer_expiry_us =
        esp_timer_get_time() +
        maap_jitter_us(MAAP_PROBE_INTERVAL_BASE_MS, MAAP_PROBE_INTERVAL_VAR_MS);
    m->state = maap_state_probe;
    avb_send_maap_msg(state, maap_msg_type_probe, &m->acquired_addr, 1, NULL,
                      0);
    avbinfo("MAAP: probing %02x:%02x:%02x:%02x:%02x:%02x for stream %d",
            m->acquired_addr[0], m->acquired_addr[1], m->acquired_addr[2],
            m->acquired_addr[3], m->acquired_addr[4], m->acquired_addr[5], i);
  }
}

void avb_maap_restart(avb_state_s *state, int stream_index, bool hold) {
  if (stream_index < 0 || stream_index >= state->num_output_streams)
    return;
  maap_stream_state_s *m = &state->maap[stream_index];
  m->acquired = false;
  m->reselect_count = 0;
  m->hold_declaration = hold;
  maap_generate_addr(state, &m->acquired_addr, stream_index);
  m->probe_count = MAAP_PROBE_RETRANSMITS;
  m->state = maap_state_probe;
  m->timer_expiry_us =
      esp_timer_get_time() +
      maap_jitter_us(MAAP_PROBE_INTERVAL_BASE_MS, MAAP_PROBE_INTERVAL_VAR_MS);
  avb_send_maap_msg(state, maap_msg_type_probe, &m->acquired_addr, 1, NULL, 0);
  avbinfo("MAAP: probing %02x:%02x:%02x:%02x:%02x:%02x for stream %d, "
          "stream ID generation %u",
          m->acquired_addr[0], m->acquired_addr[1], m->acquired_addr[2],
          m->acquired_addr[3], m->acquired_addr[4], m->acquired_addr[5],
          stream_index,
          (unsigned)state->output_streams[stream_index].stream_id_gen);
}

/* MAAP periodic tick — called from AVB main loop.
 * Handles probe retransmits and announce refresh. */
void avb_maap_tick(avb_state_s *state) {
  int64_t now = esp_timer_get_time();

  for (int i = 0; i < state->num_output_streams; i++) {
    maap_stream_state_s *m = &state->maap[i];
    if (now < m->timer_expiry_us)
      continue;

    if (m->state == maap_state_probe) {
      m->probe_count--;
      if (m->probe_count == 0) {
        /* Probing complete — address acquired */
        m->state = maap_state_defend;
        m->acquired = true;
        memcpy(state->output_streams[i].stream_dest_addr, m->acquired_addr,
               ETH_ADDR_LEN);
        if (m->hold_declaration) {
          /* The moved stream is declared at once on its new address. */
          m->hold_declaration = false;
          state->output_streams[i].last_declared = (struct timespec){0};
        }
        avb_send_maap_msg(state, maap_msg_type_announce, &m->acquired_addr, 1,
                          NULL, 0);
        m->timer_expiry_us =
            now + maap_jitter_us(MAAP_ANNOUNCE_INTERVAL_BASE_MS,
                                 MAAP_ANNOUNCE_INTERVAL_VAR_MS);
        avbinfo("MAAP: acquired %02x:%02x:%02x:%02x:%02x:%02x for stream %d",
                m->acquired_addr[0], m->acquired_addr[1], m->acquired_addr[2],
                m->acquired_addr[3], m->acquired_addr[4], m->acquired_addr[5],
                i);
      } else {
        /* Send another probe */
        avb_send_maap_msg(state, maap_msg_type_probe, &m->acquired_addr, 1,
                          NULL, 0);
        m->timer_expiry_us = now + maap_jitter_us(MAAP_PROBE_INTERVAL_BASE_MS,
                                                  MAAP_PROBE_INTERVAL_VAR_MS);
      }
    } else if (m->state == maap_state_defend) {
      /* Periodic announce refresh */
      avb_send_maap_msg(state, maap_msg_type_announce, &m->acquired_addr, 1,
                        NULL, 0);
      m->timer_expiry_us = now + maap_jitter_us(MAAP_ANNOUNCE_INTERVAL_BASE_MS,
                                                MAAP_ANNOUNCE_INTERVAL_VAR_MS);
    }
  }
}

/* Process received AVTP IEC 61883 message */
int avb_process_iec_61883(avb_state_s *state, iec_61883_6_message_s *msg) {
  return OK;
}

/* Process received AVTP AAF PCM message */
int avb_process_aaf(avb_state_s *state, aaf_pcm_message_s *msg) { return OK; }

/* Process received AVTP MAAP message */
int avb_process_maap(avb_state_s *state, maap_message_s *msg) {
  for (int i = 0; i < state->num_output_streams; i++) {
    maap_stream_state_s *m = &state->maap[i];

    /* Only handle messages that conflict with our address */
    if (!maap_addr_conflicts(&m->acquired_addr,
                             (eth_addr_t *)msg->req_start_addr))
      continue;

    switch (msg->msg_type) {
    case maap_msg_type_probe:
      /* Someone is probing our address — defend it if we own it */
      if (m->state == maap_state_defend) {
        avbinfo("MAAP: defending stream %d address against probe", i);
        avb_send_maap_msg(state, maap_msg_type_defend,
                          (eth_addr_t *)msg->req_start_addr, 1,
                          &m->acquired_addr, 1);
      } else if (m->state == maap_state_probe) {
        /* We're also probing — lower MAC yields. Compare our MAC vs sender.
         * For simplicity, restart with a new address. The next probe
         * goes out on the armed timer — probing inline here turns a
         * persistent conflict into a wire-speed probe/defend storm. */
        avbinfo("MAAP: probe conflict on stream %d, selecting new address", i);
        m->reselect_count++;
        maap_generate_addr(state, &m->acquired_addr, i);
        m->probe_count = MAAP_PROBE_RETRANSMITS;
        m->timer_expiry_us =
            esp_timer_get_time() + maap_jitter_us(MAAP_PROBE_INTERVAL_BASE_MS,
                                                  MAAP_PROBE_INTERVAL_VAR_MS);
      }
      break;

    case maap_msg_type_defend:
      /* Our probe was defended — pick a new address; next probe on
       * the armed timer (see probe-conflict case). */
      if (m->state == maap_state_probe) {
        avbinfo("MAAP: probe defended on stream %d, selecting new address", i);
        m->reselect_count++;
        maap_generate_addr(state, &m->acquired_addr, i);
        m->probe_count = MAAP_PROBE_RETRANSMITS;
        m->timer_expiry_us =
            esp_timer_get_time() + maap_jitter_us(MAAP_PROBE_INTERVAL_BASE_MS,
                                                  MAAP_PROBE_INTERVAL_VAR_MS);
      }
      break;

    case maap_msg_type_announce:
      /* Conflicting announce — yield and restart with new address;
       * next probe on the armed timer. */
      if (m->state == maap_state_defend) {
        avbinfo("MAAP: conflicting announce on stream %d, restarting", i);
        m->acquired = false;
        m->reselect_count++;
        maap_generate_addr(state, &m->acquired_addr, i);
        m->state = maap_state_probe;
        m->probe_count = MAAP_PROBE_RETRANSMITS;
        m->timer_expiry_us =
            esp_timer_get_time() + maap_jitter_us(MAAP_PROBE_INTERVAL_BASE_MS,
                                                  MAAP_PROBE_INTERVAL_VAR_MS);
      }
      break;

    default:
      break;
    }
  }
  return OK;
}

/* Bridge MSRP admission control: per IEEE 802.1Q-2018 §35.2.2.8.4,
 * SR Class A is allotted at most 75 % of port bandwidth; Class B
 * shares that budget. Over-budget TALKER_ADVERTISE propagates as
 * TALKER_FAILED (insufficient_bandwidth_for_traffic_class). Wi-Fi
 * skips Class A entirely — no listener can honor the 125 µs SLA. */

#ifdef CONFIG_ESP_AVB_ROLE_BRIDGE

static avb_admission_class_s s_admission[CONFIG_ESP_AVB_NUM_PORTS]
                                        [AVB_SR_CLASS_COUNT];

int avb_srp_admission_init(avb_state_s *state) {
  for (int p = 0; p < CONFIG_ESP_AVB_NUM_PORTS; p++) {
    /* Per-port link rate from the new typology. link_speed_mbps is the
     * nominal PHY-rate cap (1000 for gigabit eth, ~150 for Wi-Fi 6 STA).
     * Falls back to 0 if unset (admission then rejects all on this port). */
    uint32_t link_rate = (uint32_t)state->port[p].link_speed_mbps * 1000000u;
    for (int c = 0; c < AVB_SR_CLASS_COUNT; c++) {
      s_admission[p][c].link_rate_bps = link_rate;
      s_admission[p][c].admitted_bps = 0;
      s_admission[p][c].cap_bps = link_rate * 3u / 4u;
    }
    ESP_LOGI("avb_srp", "admission port%d: link=%u Mbps cap=%u bps%s", p,
             (unsigned)state->port[p].link_speed_mbps,
             (unsigned)(link_rate * 3u / 4u),
             link_rate == 0 ? "  (0 = reject-all)" : "");
  }
  ESP_LOGI("avb_srp", "MSRP admission init; 75%% cap per SR class per port");
  return 0;
}

void avb_srp_admission_stop(avb_state_s *state) { (void)state; }

uint32_t avb_srp_admission_link_rate_bps(int port_index) {
  if (port_index < 0 || port_index >= CONFIG_ESP_AVB_NUM_PORTS)
    return 0;
  return s_admission[port_index][0].link_rate_bps;
}

void avb_srp_admission_set_link_speed(int port_index, uint32_t link_mbps) {
  if (port_index < 0 || port_index >= CONFIG_ESP_AVB_NUM_PORTS)
    return;
  uint32_t link_rate = link_mbps * 1000000u;
  for (int c = 0; c < AVB_SR_CLASS_COUNT; c++) {
    s_admission[port_index][c].link_rate_bps = link_rate;
    s_admission[port_index][c].cap_bps = link_rate * 3u / 4u;
  }
  ESP_LOGI("avb_srp", "admission port%d: link=%u Mbps cap=%u bps", port_index,
           (unsigned)link_mbps, (unsigned)(link_rate * 3u / 4u));
}

int avb_srp_admission_try_admit(int port_index, avb_sr_class_e cls,
                                uint32_t request_bps) {
  if (port_index < 0 || port_index >= CONFIG_ESP_AVB_NUM_PORTS)
    return -1;
  if (cls < 0 || cls >= AVB_SR_CLASS_COUNT)
    return -1;
  avb_admission_class_s *e = &s_admission[port_index][cls];
  if (e->cap_bps == 0) {
    return -2; /* -ENOSPC: link rate not yet known (Wi-Fi port not up) */
  }
  if (e->admitted_bps + request_bps > e->cap_bps) {
    return -2; /* -ENOSPC: would exceed 75 % cap */
  }
  e->admitted_bps += request_bps;
  /* Push the new aggregate idle_slope into the FQTSS shaper so the
   * credit refill rate matches the admitted bandwidth. */
  avb_fqtss_set_idle_slope(port_index, cls, (int64_t)e->admitted_bps);
  return 0;
}

void avb_srp_admission_release(int port_index, avb_sr_class_e cls,
                               uint32_t request_bps) {
  if (port_index < 0 || port_index >= CONFIG_ESP_AVB_NUM_PORTS)
    return;
  if (cls < 0 || cls >= AVB_SR_CLASS_COUNT)
    return;
  avb_admission_class_s *e = &s_admission[port_index][cls];
  if (e->admitted_bps > request_bps) {
    e->admitted_bps -= request_bps;
  } else {
    e->admitted_bps = 0;
  }
  avb_fqtss_set_idle_slope(port_index, cls, (int64_t)e->admitted_bps);
}

#endif /* CONFIG_ESP_AVB_ROLE_BRIDGE */
