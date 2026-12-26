#include "BpuFtb.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace bpuf {

void BpuFtb::reset() {
  ftb0_.init(FTB_S0_N, FTB_S0_W, FTB_S0_TAGB, FTB_S0_TGTB);
  ftb1_.init(FTB_S1_N, FTB_S1_W, FTB_S1_TAGB, 0);
  aftb_.init();
  far_hi_.init();
  constexpr int ah_w = 2;
  constexpr int ah_b = BPU_EX_TAGE_BANKS;
  ah_ex_tage_.init(EX_TAGE_N, ah_b, 0x3fu, ah_w);
  aitt_.init();
  back_tage_.init();
  sc_.init();
  loop_.reset();
}

pc_t BpuFtb::btbx_decode_slot(pc_t base, bool ent_carried, const FtbSlot &sl, int k) const {
  if (k < FTB_SLOTS - 1) {
    const pc_t bpc = (sl.offset == 0 && ent_carried)
                         ? (base - SLOT_BYTES)
                         : (base + static_cast<pc_t>(sl.offset) * SLOT_BYTES);
    return btbx_decode_off12(bpc, sl.off12);
  }
  if (sl.is_far) return far_hi_.decode(base, sl.far_idx, sl.tgt20);
  return btbx_tgt20_unpack(base, sl.tgt20);
}

void BpuFtb::btbx_decode_ent(pc_t base, const FtbEnt &in, FtbEnt &out) const {
  out = in;
  for (int k = 0; k < FTB_SLOTS; k++) {
    if (in.s[k].carried) std::abort(); // invariant: carried is stored strictly at block level (ent.carried)
    if (!out.s[k].valid) continue;
    if (k < FTB_SLOTS - 1) out.s[k].type = BR_DIRECT;
    out.s[k].carried = (out.s[k].offset == 0) && in.carried;
    out.s[k].target = btbx_decode_slot(base, in.carried, out.s[k], k);
  }
}

FtbBlkIdx BpuFtb::make_ahead_index(pc_t key_base, pc_t cur_base, const uint16_t ex_fh[EX_FH_K][EX_TN],
                                  const uint16_t (*tag_ex_fh)[EX_TN],
                                  uint64_t prev_base, bool is_self0) {
  FtbBlkIdx ix;
  const uint32_t wk = static_cast<uint32_t>(key_base >> SLOT_SHIFT);
  const uint32_t wc = static_cast<uint32_t>(cur_base >> SLOT_SHIFT);
  const uint16_t (*tfh)[EX_TN] = (tag_ex_fh != nullptr) ? tag_ex_fh : ex_fh;
  const uint32_t sec = (!is_self0 && prev_base != 0)
                           ? (static_cast<uint32_t>(prev_base >> 1) ^ static_cast<uint32_t>(prev_base >> 7))
                           : 0u;
  const uint32_t self_xor = is_self0 ? 0x2aau : 0u;
  ix.w = wk;
  ix.base_idx = wk ^ (wk >> 11);
  for (int t = 0; t < TN; t++) {
    const int e = AH_EX_MAP[t];
    ix.idx[t] = wk ^ (wk >> 10) ^ uint32_t(ex_fh[0][e]);
    ix.tag[t] = static_cast<uint16_t>((wc ^ (wc >> 10) ^ wk ^ uint32_t(tfh[1][e]) ^ (uint32_t(tfh[2][e]) << 1) ^ sec ^ self_xor) & FTB_TAGE_TAG_MASK);
  }
  for (int k = 0; k < ITT_MAX_EXT; k++) {
    const int e = ITT_EX_MAP4[k];
    ix.itt_idx[k] = wk ^ (wk >> 10) ^ uint32_t(ex_fh[0][e]);
    ix.itt_tag[k] = static_cast<uint16_t>((wc ^ (wc >> 10) ^ wk ^ uint32_t(tfh[1][e]) ^ (uint32_t(tfh[2][e]) << 1) ^ sec ^ self_xor) & FTB_TAGE_TAG_MASK);
  }
  return ix;
}

void BpuFtb::ahead_read_tage_itt_ways(pc_t key_base, const uint16_t key_ex_fh[EX_FH_K][EX_TN], FtbAhRaw &r,
                              uint8_t tage_sup0, uint8_t tage_sup1, uint8_t itt_sup) const {
  const ExTageIdx ex_ix = make_ahead_ex_tage_index(key_base, 0, key_ex_fh, ah_ex_tage_.S);
  ah_ex_tage_.read_ways(ex_ix, r.ex_tage_raw, tage_sup0, tage_sup1);
  const FtbBlkIdx ix = make_ahead_index(key_base, 0, key_ex_fh);
  aitt_.read(ix, r.itt_raw, itt_sup);
}

void BpuFtb::ahead_dir_itt_select(pc_t cur_base, const uint16_t cur_ex_fh[EX_FH_K][EX_TN],
                          const FtbAhPipe &ah, AhDirIttOut &out, AhMeta *meta_out,
                          pc_t prev_base, bool is_self0) const {
  out = AhDirIttOut{};
  if (meta_out) *meta_out = AhMeta{};
  if (!ah.valid) return;
  out.valid = true;
  const ExTageIdx ex_ix = make_ahead_ex_tage_index(ah.key_base, cur_base, ah.key_ex_fh, ah_ex_tage_.S,
                                                   cur_ex_fh, prev_base, is_self0);
  const FtbBlkIdx ix = make_ahead_index(ah.key_base, cur_base, ah.key_ex_fh, cur_ex_fh, prev_base, is_self0);
  if (meta_out) std::memcpy(meta_out->train_idx, ex_ix.idx, sizeof ex_ix.idx);
  const bool path_bit = !is_self0 && ah.path_bit;
  if (meta_out) meta_out->path_bit = path_bit;
  const uint8_t ua = ah_ex_tage_.use_alt[(ex_ix.w >> 2) & 15u];
  for (int k = 0; k < FTB_SLOTS; k++) {
    const int phys_sl = (k & (ExBlockTage::PHYS_SLOTS - 1)) ^ int(path_bit);
    const uint16_t tag_xor = (k >= ExBlockTage::PHYS_SLOTS) ? 0x400u : 0u;
    const ExBlockTage::RawSlot &r = ah.raw.ex_tage_raw.s[phys_sl];
    int pcpn = EX_TN, altpcpn = EX_TN;
    int prov_w = 0, alt_w = 0;
    for (int t = 0; t < EX_TN; t++) {
      const uint16_t tgt_tag = static_cast<uint16_t>(ex_ix.tag[t] ^ tag_xor);
      for (int w = 0; w < ah_ex_tage_.W; w++) {
        if (((r.sup_mask_w[w] >> t) & 1u) != 0) continue;
        if (r.tag[t][w] == tgt_tag) {
          altpcpn = pcpn;
          alt_w = prov_w;
          pcpn = t;
          prov_w = w;
          break;
        }
      }
    }
    const uint8_t prov_cnt = (pcpn < EX_TN) ? r.cnt[pcpn][prov_w] : 0;
    const bool weak = (pcpn < EX_TN) && (prov_cnt == 3 || prov_cnt == 4);
    const bool ulow = (pcpn < EX_TN) && (r.useful[pcpn][prov_w] == 0);
    out.s[k].pcpn = static_cast<uint8_t>(pcpn);
    out.s[k].prov_dir = (pcpn < EX_TN) && (prov_cnt >= 4);
    out.s[k].alt_is_tagged = (altpcpn < EX_TN);
    out.s[k].alt_dir = (altpcpn < EX_TN) ? (r.cnt[altpcpn][alt_w] >= 4) : false;
    out.s[k].use_alt = (pcpn < EX_TN) && weak && ulow && (ua <= 8);
    if (meta_out) {
      auto &sm = meta_out->ex_tage.s[k];
      sm.pcpn = out.s[k].pcpn;
      sm.prov_way = static_cast<uint8_t>(prov_w);
      sm.prov_cnt = prov_cnt;
      sm.prov_u = (pcpn < EX_TN) ? r.useful[pcpn][prov_w] : 0;
      for (int t = 0; t < EX_TN; t++) {
        for (int w = 0; w < ah_ex_tage_.W; w++) sm.useful[t][w] = r.useful[t][w];
      }
    }
  }
  out.itt_hit = aitt_.select(ix, ah.raw.itt_raw, out.itt_tgt, meta_out ? &meta_out->itt : nullptr);
}

bool BpuFtb::build_uftb_ent(const FtbEnt &src, uint16_t tag, const FtbEnt *existing,
                           bool pref_v, uint8_t pref_off, bool has_taken,
                           FtbEnt &dst, bool &skip_write) {
  dst = FtbEnt{};
  dst.valid = true;
  dst.tag = tag;
  skip_write = false;
  auto copy_slot_bias = [&](int k) {
    dst.s[k] = src.s[k];
    dst.s[k].ctr = (src.s[k].ctr >= 2) ? 2 : 0;
  };
  auto pick_best = [&](int exclude_k, bool prefer_existing) -> int {
    if (prefer_existing && existing && existing->valid) {
      int best = -1, best_score = -1;
      for (int k = 0; k < FTB_SLOTS; k++) {
        if (k == exclude_k || !existing->s[k].valid || !src.s[k].valid) continue;
        const int sc = (src.s[k].type != BR_DIRECT ? 100 : int(src.s[k].ctr) * 16) + (15 - int(src.s[k].offset));
        if (sc > best_score) { best_score = sc; best = k; }
      }
      if (best >= 0) return best;
    }
    int best = -1, best_score = -1;
    for (int k = 0; k < FTB_SLOTS; k++) {
      if (k == exclude_k || !src.s[k].valid) continue;
      const int sc = (src.s[k].type != BR_DIRECT ? 100 : int(src.s[k].ctr) * 16) + (15 - int(src.s[k].offset));
      if (sc > best_score) { best_score = sc; best = k; }
    }
    return best;
  };
  if (!has_taken) {
    if (!existing || !existing->valid) return false;
    // Only refresh if pref_off matches a slot currently kept in uFTB; never clobber a taken slot with a NT branch!
    bool match_existing = !pref_v;
    if (pref_v) {
      for (int k = 0; k < FTB_SLOTS; k++) {
        if (existing->s[k].valid && existing->s[k].offset == pref_off) { match_existing = true; break; }
      }
    }
    if (!match_existing) {
      skip_write = true;
      return false;
    }
    bool any_v = false, has_off0 = false;
    int cnt = 0;
    for (int k = 0; k < FTB_SLOTS; k++) {
      if (existing->s[k].valid && src.s[k].valid && cnt < 2) {
        copy_slot_bias(k);
        if (dst.s[k].offset == 0) has_off0 = true;
        any_v = true;
        cnt++;
      }
    }
    dst.carried = has_off0 && src.carried;
    return any_v;
  }
  int k1 = -1;
  if (pref_v) {
    for (int k = 0; k < FTB_SLOTS; k++) {
      if (src.s[k].valid && src.s[k].offset == pref_off) { k1 = k; break; }
    }
  }
  if (k1 < 0) k1 = pick_best(-1, false);
  if (k1 < 0) return false;
  copy_slot_bias(k1);
  bool has_off0 = (dst.s[k1].offset == 0);
  const int k2 = pick_best(k1, true);
  if (k2 >= 0) {
    copy_slot_bias(k2);
    if (dst.s[k2].offset == 0) has_off0 = true;
  }
  dst.carried = has_off0 && src.carried;
  return true;
}

void BpuFtb::mirror_ent_to_ftb0(pc_t base, const FtbEnt &main_ent, bool has_taken,
                        bool pref_v, uint8_t pref_off) {
  const uint32_t s = ftb0_.index(base);
  const uint16_t tg = ftb0_.tag(base);
  int hit = -1;
  for (int w = 0; w < ftb0_.W; w++) {
    if (ftb0_.e[s * ftb0_.W + w].valid && ftb0_.e[s * ftb0_.W + w].tag == tg) { hit = w; break; }
  }
  FtbEnt u{};
  bool skip_wr = false;
  const FtbEnt *ex = (hit >= 0) ? &ftb0_.e[s * ftb0_.W + hit] : nullptr;
  const bool any_v = build_uftb_ent(main_ent, tg, ex, pref_v, pref_off, has_taken, u, skip_wr);
  if (skip_wr) return;
  if (hit >= 0) {
    if (any_v) {
      u.valid = true;
      ftb0_.write_ent(s, hit, u);
      ftb0_.rrpv[s * ftb0_.W + hit] = 0;
    } else {
      ftb0_.e[s * ftb0_.W + hit].valid = false;
      ftb0_.sync_tag(s, hit);
    }
  } else if (has_taken && any_v) {
    int vic = ftb0_.find_tag_way(s, FtbTab::kInvalidTag);
    if (vic < 0) {
      uint8_t max_r = 0;
      for (int w = 0; w < ftb0_.W; w++) max_r = std::max(max_r, ftb0_.rrpv[s * ftb0_.W + w]);
      const uint8_t delta = static_cast<uint8_t>(3u - max_r);
      for (int w = 0; w < ftb0_.W; w++) {
        uint8_t r = static_cast<uint8_t>(ftb0_.rrpv[s * ftb0_.W + w] + delta);
        ftb0_.rrpv[s * ftb0_.W + w] = r;
        if (vic < 0 && r >= 3) vic = w;
      }
      if (vic < 0) vic = 0;
    }
    u.valid = true;
    ftb0_.write_ent(s, vic, u);
    ftb0_.rrpv[s * ftb0_.W + vic] = 0;
  }
}

int BpuFtb::upsert_branch(pc_t base, FtbEnt &ent, const FtbTrkBr &b, FarAllocPlan &far_plan) const {
  if (b.carried && b.offset != 0) std::abort(); // invariant: carried => offset == 0
  far_plan = FarAllocPlan{};
  const pc_t tgt38 = sv39_va_roundtrip(b.target);
  const pc_t bpc = (b.offset == 0 && b.carried)
                       ? (base - SLOT_BYTES)
                       : (base + static_cast<pc_t>(b.offset) * SLOT_BYTES);

  auto sync_ent_carried = [&]() {
    if (b.offset == 0) {
      ent.carried = b.carried;
    } else {
      bool has_off0 = false;
      for (int k = 0; k < FTB_SLOTS; k++) if (ent.s[k].valid && ent.s[k].offset == 0) has_off0 = true;
      if (!has_off0) ent.carried = false;
    }
  };

  auto encode_cond_slot = [&](FtbSlot &sl, bool upd_tgt) {
    sl.type = BR_DIRECT;
    sl.carried = false;
    sl.is_rvc = false;
    sl.target = 0;
    sl.tgt20 = 0;
    sl.is_far = false;
    sl.far_idx = 0;
    if (upd_tgt) {
      sl.off12 = btbx_off12_fits(bpc, tgt38) ? btbx_encode_off12(bpc, tgt38) : 0;
    }
  };

  auto encode_tail_slot = [&](FtbSlot &sl, bool upd_tgt) {
    sl.type = b.type;
    sl.carried = false;
    sl.is_rvc = b.is_rvc;
    sl.off12 = 0;
    sl.target = 0;
    if (!upd_tgt) return;
    const bool is_far = b.actual_dir && (b.type != BR_RET) && !btbx_tgt20_fits(base, tgt38);
    if (is_far) {
      sl.is_far = true;
      sl.far_idx = far_hi_.plan_alloc(tgt38, far_plan);
      sl.tgt20 = btbx_tgt20_pack(tgt38);
    } else {
      sl.is_far = false;
      sl.far_idx = 0;
      sl.tgt20 = btbx_tgt20_pack(tgt38);
    }
  };

  if (b.type == BR_DIRECT) {
    for (int k = 0; k < FTB_SLOTS; k++) {
      if (ent.s[k].valid && ent.s[k].offset == b.offset) {
        if (k < FTB_SLOTS - 1) encode_cond_slot(ent.s[k], b.actual_dir);
        else encode_tail_slot(ent.s[k], b.actual_dir);
        ent.s[k].ctr = b.actual_dir ? (ent.s[k].ctr < 3 ? ent.s[k].ctr + 1 : 3)
                                    : (ent.s[k].ctr > 0 ? ent.s[k].ctr - 1 : 0);
        sync_ent_carried();
        return k;
      }
    }
    int pos = -1;
    for (int k = 0; k < FTB_SLOTS; k++) if (!ent.s[k].valid) { pos = k; break; }
    if (pos < 0) {
      if (!b.actual_dir) return -1;
      int min_c = 99;
      for (int k = 0; k < FTB_SLOTS; k++) {
        if (ent.s[k].type == BR_DIRECT && int(ent.s[k].ctr) < min_c) { min_c = ent.s[k].ctr; pos = k; }
      }
      if (pos < 0) pos = 0;
    }
    FtbSlot ns{};
    ns.valid = true;
    ns.offset = b.offset;
    ns.ctr = b.actual_dir ? 2 : 1;
    if (pos < FTB_SLOTS - 1) encode_cond_slot(ns, true);
    else encode_tail_slot(ns, true);
    ent.s[pos] = ns;
    sync_ent_carried();
    return pos;
  }

  // Unconditional jump -> tail slot 3 (clear stale alias in slots 0..2; rescue slot-3 BR_DIRECT if free slot exists)
  for (int k = 0; k < FTB_SLOTS - 1; k++) {
    if (ent.s[k].valid && ent.s[k].offset == b.offset) ent.s[k] = FtbSlot{};
  }
  constexpr int TAIL = FTB_SLOTS - 1;
  if (ent.s[TAIL].valid && ent.s[TAIL].offset == b.offset) {
    encode_tail_slot(ent.s[TAIL], b.actual_dir);
    ent.s[TAIL].ctr = 3;
    sync_ent_carried();
    return TAIL;
  }
  if (ent.s[TAIL].valid && ent.s[TAIL].type == BR_DIRECT) {
    int free_c = -1;
    for (int k = 0; k < TAIL; k++) if (!ent.s[k].valid) { free_c = k; break; }
    if (free_c >= 0) {
      const FtbSlot &old_t = ent.s[TAIL];
      const pc_t old_bpc = (old_t.offset == 0 && ent.carried)
                               ? (base - SLOT_BYTES)
                               : (base + static_cast<pc_t>(old_t.offset) * SLOT_BYTES);
      const pc_t old_tgt = btbx_decode_slot(base, ent.carried, old_t, TAIL);
      if (btbx_off12_fits(old_bpc, old_tgt)) {
        FtbSlot rescued{};
        rescued.valid = true;
        rescued.offset = old_t.offset;
        rescued.carried = false;
        rescued.is_rvc = false;
        rescued.type = BR_DIRECT;
        rescued.ctr = old_t.ctr;
        rescued.off12 = btbx_encode_off12(old_bpc, old_tgt);
        ent.s[free_c] = rescued;
      }
    }
  }
  FtbSlot ns{};
  ns.valid = true;
  ns.offset = b.offset;
  ns.ctr = 3;
  encode_tail_slot(ns, true);
  ent.s[TAIL] = ns;
  sync_ent_carried();
  return TAIL;
}

void BpuFtb::apply_train_ev(const FtbTrainEv &ev) {
  FtbEnt *main_ent = nullptr;
  if (ev.nbr > 0) {
    const uint32_t s = ftb1_.index(ev.start);
    const uint16_t t = ftb1_.tag(ev.start);
    int hit = -1;
    for (int w = 0; w < ftb1_.W; w++) if (ftb1_.e[s * ftb1_.W + w].valid && ftb1_.e[s * ftb1_.W + w].tag == t) { hit = w; break; }
    if (hit < 0) {
      int vic = -1;
      for (int w = 0; w < ftb1_.W; w++) if (!ftb1_.e[s * ftb1_.W + w].valid) { vic = w; break; }
      if (vic < 0) vic = ftb1_.plru.victim(s);
      hit = vic;
      FtbEnt &en = ftb1_.e[s * ftb1_.W + hit];
      en = FtbEnt{};
      en.valid = true;
      en.tag = t;
    }
    FtbEnt &en = ftb1_.e[s * ftb1_.W + hit];
    for (int i = 0; i < ev.nbr; i++) {
      FarAllocPlan fp{};
      upsert_branch(ev.start, en, ev.br[i], fp);
      if (fp.valid) far_hi_.apply_alloc(fp);
    }
    bool any_v = false;
    for (int k = 0; k < FTB_SLOTS; k++) if (en.s[k].valid) any_v = true;
    if (!any_v) { en.valid = false; en.carried = false; }
    else { ftb1_.touch_lru(s, hit); main_ent = &en; }
    ftb1_.sync_tag(s, hit);
  }
  bool any_taken = false;
  bool pref_v = false;
  uint8_t pref_off = 0;
  for (int i = 0; i < ev.nbr; i++) {
    if (ev.br[i].actual_dir) {
      any_taken = true;
      if (!pref_v) { pref_v = true; pref_off = ev.br[i].offset; }
    }
  }
  if (main_ent) mirror_ent_to_ftb0(ev.start, *main_ent, any_taken, pref_v, pref_off);
  if (main_ent && ev.ah_v && ev.nbr > 0) {
    const FtbBlkIdx aix = make_ahead_index(ev.ah_key_base, ev.start, ev.ah_key_ex_fh, ev.ex_fh);
    const ExTageIdx aex = make_ahead_ex_tage_index(ev.ah_key_base, ev.start, ev.ah_key_ex_fh, ah_ex_tage_.S, ev.ex_fh);
    for (int i = 0; i < ev.nbr; i++) {
      const FtbTrkBr &b = ev.br[i];
      if (b.type == BR_DIRECT) {
        int sl = -1;
        for (int k = 0; k < FTB_SLOTS; k++) if (main_ent->s[k].valid && main_ent->s[k].offset == b.offset) { sl = k; break; }
        if (sl >= 0) ah_ex_tage_.update_slot(aex, sl, b.actual_dir, nullptr, int(main_ent->s[sl].ctr));
      }
      if (br_ind(b.type) && b.actual_dir) aitt_.update(aix, b.target);
    }
  }
}

void BpuFtb::compute_commit_plan(const FtbBlkRec &rc, const FtbTrkBr &b, CommitPlan &p) const {
  p = CommitPlan{};
  p.valid = true;
  p.ev_has_taken = b.actual_dir;
  p.ev.start = rc.base;
  p.ev.nbr = 1;
  p.ev.br[0] = b;

  // 1. Main FTB1 (meta + WRBypass + commit-time PLRU victim)
  const uint32_t s = ftb1_.index(rc.base);
  const uint16_t tg = ftb1_.tag(rc.base);
  uint8_t way = 0;
  FtbEnt old_ent{};
  bool had_hit = false;
  if (ftb1_.wrb.lookup(s, tg, way, old_ent)) {
    had_hit = old_ent.valid && (old_ent.tag == tg);
  } else if (rc.ftb1_meta.hit) {
    had_hit = true;
    old_ent = rc.ftb1_meta.ent;
    way = rc.ftb1_meta.way;
  } else {
    way = ftb1_.plru.victim(s);
  }
  FtbEnt en = had_hit ? old_ent : FtbEnt{};
  if (!had_hit) {
    en.valid = true;
    en.tag = tg;
  }
  const int sl = upsert_branch(rc.base, en, b, p.far_alloc);
  bool any_v = false;
  for (int k = 0; k < FTB_SLOTS; k++) if (en.s[k].valid) any_v = true;
  if (!any_v) { en.valid = false; en.carried = false; }
  p.ftb1_s = s;
  p.ftb1_tag = tg;
  p.ftb1_way = way;
  p.ftb1_ent = en;
  p.ftb1_wr = any_v && (!had_hit || !en.payload_eq(old_ent));

  const bool slot_meta_ok = rc.ftb1_meta.hit && (sl >= 0) && rc.ftb1_meta.ent.s[sl].valid &&
                            (rc.ftb1_meta.ent.s[sl].offset == b.offset);

  // 2. 2-Ahead ExBlockTage / ITT inputs registered 1 cycle (tage_update_q / itt_update_q -> T2)
  const bool has_ah = rc.ah_v || rc.ah_self0;
  if (has_ah) {
    const bool is_s0 = !rc.ah_v && rc.ah_self0;
    const pc_t kbase = is_s0 ? rc.base : rc.ah_key_base;
    const uint16_t (*kfh)[EX_TN] = is_s0 ? rc.ex_fh : rc.ah_key_ex_fh;
    const pc_t pbase = is_s0 ? 0 : rc.prev_base;
    if (b.type == BR_DIRECT && any_v && sl >= 0) {
      ExTageIdx aex = make_ahead_ex_tage_index(kbase, rc.base, kfh, ah_ex_tage_.S, rc.ex_fh, pbase, is_s0);
      {
        if (std::memcmp(rc.train_idx, aex.idx, sizeof aex.idx)) std::abort();
        std::memcpy(aex.idx, rc.train_idx, sizeof aex.idx);
        const uint32_t wk = static_cast<uint32_t>(kbase >> 1);
        for (int t = 0; t < EX_TN; t++) {
          const uint32_t recon1 = ex_tage_skew_idx1(wk, rc.train_idx[t], t, ah_ex_tage_.mask);
          if (recon1 != aex.idx1[t]) std::abort();
          aex.idx1[t] = recon1;
          if (sl >= ExBlockTage::PHYS_SLOTS) aex.tag[t] ^= 0x400u;
        }
      }
      p.tage_upd.valid = true;
      p.tage_upd.ix = aex;
      p.tage_upd.slot = (sl & (ExBlockTage::PHYS_SLOTS - 1)) ^ int(rc.path_bit);
      p.tage_upd.dir = b.actual_dir;
      p.tage_upd.base_ctr = int(en.s[sl].ctr);
      p.tage_upd.meta_valid = slot_meta_ok;
      p.tage_upd.meta = rc.ah_ex_tage_meta.s[sl];
    }
    if (br_ind(b.type) && b.actual_dir) {
      FtbBlkIdx aix = make_ahead_index(kbase, rc.base, kfh, rc.ex_fh, pbase, is_s0);
      const auto wk = static_cast<uint32_t>(kbase >> SLOT_SHIFT);
      for (int k=0; k<ITT_MAX_EXT; ++k) {
        const auto idx = (rc.train_idx[ITT_EX_MAP4[k]] ^ (wk >> 10) ^ (wk >> 11)) & BlockItt::mask;
        if ((aix.itt_idx[k] & BlockItt::mask) != idx) std::abort();
        aix.itt_idx[k] = idx;
      }
      p.itt_upd.valid = true;
      p.itt_upd.ix = aix;
      p.itt_upd.target = sv39_va_roundtrip(b.target);
      p.itt_upd.meta = rc.ah_itt_meta;
    }
  }
  // 3. BackTAGE 4t & Compact SC commit updates (zero-T0-read from u_rec metadata!)
  if (b.type == BR_DIRECT && any_v && sl >= 0) {
    if (slot_meta_ok && rc.bt_meta.valid) {
      p.bt_upd.valid = true;
      p.bt_upd.ix = rc.bt_meta.ix;
      p.bt_upd.slot = sl;
      p.bt_upd.real_dir = b.actual_dir;
      p.bt_upd.final_pred = b.pred_dir;
      p.bt_upd.main_dir = rc.ah_ex_tage_meta.s[sl].pred;
      p.bt_upd.m = rc.bt_meta.s[sl];
    }
    // 2-bit per-slot S2 pre-filter (only enqueue SC RMW when sc_pred != actual || sc_low_conf)
    bool sc_need_upd = true;
    if (rc.ftb1_meta.hit && slot_meta_ok) {
      const bool sp = ((rc.sc_pred_mask >> sl) & 1u) != 0;
      const bool lc = ((rc.sc_low_conf_mask >> sl) & 1u) != 0;
      sc_need_upd = (sp != b.actual_dir) || lc;
    }
    if (sc_need_upd) {
      p.sc_upd.valid = true;
      p.sc_upd.slot = sl;
      p.sc_upd.real_dir = b.actual_dir;
      p.sc_upd.ix = sc_.make_idx(static_cast<uint32_t>(rc.base >> SLOT_SHIFT),
                                 rc.sc_fh, rc.sc_cghr, rc.sc_bw_hist, rc.sc_imli, rc.sc_blk_lht);
      const bool use_bt_ctx = slot_meta_ok && rc.bt_meta.valid && rc.bt_meta.s[sl].used;
      if (use_bt_ctx) {
        p.sc_upd.prov_hit = true;
        p.sc_upd.tage_pred = rc.bt_meta.s[sl].pred();
        p.sc_upd.prov_cnt = rc.bt_meta.s[sl].prov_cnt;
        p.sc_upd.base_cnt = rc.ah_ex_tage_meta.s[sl].base_cnt;
        p.sc_upd.alt_pred = rc.ah_ex_tage_meta.s[sl].pred;
      } else if (slot_meta_ok) {
        const auto &sm = rc.ah_ex_tage_meta.s[sl];
        p.sc_upd.prov_hit = has_ah && (sm.pcpn < EX_TN);
        p.sc_upd.tage_pred = sm.pred;
        p.sc_upd.prov_cnt = sm.prov_cnt;
        p.sc_upd.base_cnt = sm.base_cnt;
        p.sc_upd.alt_pred = sm.alt;
      } else {
        p.sc_upd.prov_hit = false;
        p.sc_upd.tage_pred = false;
        p.sc_upd.prov_cnt = 1;
        p.sc_upd.base_cnt = 1;
        p.sc_upd.alt_pred = false;
      }
      bool lo = false, med = false, hi = false;
      CompactSc::bias_ways_of(p.sc_upd.tage_pred, p.sc_upd.prov_hit, p.sc_upd.prov_cnt,
                              p.sc_upd.base_cnt, p.sc_upd.alt_pred,
                              p.sc_upd.bway[0], p.sc_upd.bway[1], p.sc_upd.bway[2], lo, med, hi);
    }
  }
}

void BpuFtb::compute_tage_plan(const TageUpdPipe &u, ExBlockTage::WritePlan &wp) const {
  wp = ExBlockTage::WritePlan{};
  if (!u.valid) return;
  ExBlockTage::Pred ep;
  ah_ex_tage_.compute_plan_from_meta(u.ix, u.slot, u.dir, u.meta_valid, u.meta, wp, ep, u.base_ctr);
}

void BpuFtb::compute_itt_plan(const IttUpdPipe &u, BlockItt::WritePlan &wp) const {
  wp = BlockItt::WritePlan{};
  if (!u.valid) return;
  aitt_.compute_plan_from_meta(u.ix, u.target, true, u.meta, wp);
}

void BpuFtb::s0_read_set(pc_t base, FtbEnt out_set[FTB_S1_W]) const {
  const uint32_t s = ftb1_.index(base);
  for (int w = 0; w < FTB_S1_W; w++) out_set[w] = ftb1_.e[s * ftb1_.W + w];
}

void BpuFtb::s1_match_set(pc_t base, const FtbEnt in_set[FTB_S1_W], FtbRaw &r) const {
  r.ftb_hit = false;
  r.ftb_meta.hit = false;
  r.self0_v = false;
  const uint16_t tg = ftb1_.tag(base);
  for (int w = 0; w < FTB_S1_W; w++) {
    if (in_set[w].valid && in_set[w].tag == tg) {
      r.ftb_hit = true;
      r.ent = in_set[w];
      r.ftb_meta.hit = true;
      r.ftb_meta.way = static_cast<uint8_t>(w);
      r.ftb_meta.ent = in_set[w];
      return;
    }
  }
}

void BpuFtb::apply_ftb1_write(uint32_t s, uint8_t way, const FtbEnt &ent) {
  ftb1_.write_ent(s, way, ent);
}

void BpuFtb::apply_commit_ftb_meta(const CommitPlan &p) {
  if (!p.valid) return;
  if (p.far_alloc.valid) far_hi_.apply_alloc(p.far_alloc);
  if (p.ftb1_wr) {
    ftb1_.wrb.insert(p.ftb1_s, p.ftb1_tag, p.ftb1_way, p.ftb1_ent);
    ftb1_.plru.touch(p.ftb1_s, p.ftb1_way);
  }
}

void BpuFtb::apply_tage_itt_plans(const ExBlockTage::WritePlan &tage_wp, const BlockItt::WritePlan &itt_wp) {
  if (tage_wp.valid) ah_ex_tage_.apply_plan(tage_wp, false);
  if (itt_wp.wr_mask != 0) aitt_.apply_plan(itt_wp);
}

void BpuFtb::apply_ftb1_clr_write(uint32_t s, uint16_t tg, uint8_t way, const FtbEnt &ent) {
  ftb1_.write_ent(s, way, ent);
  ftb1_.wrb.insert(s, tg, way, ent);
}

}  // namespace bpuf
