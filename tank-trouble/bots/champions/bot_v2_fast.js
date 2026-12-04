// V2 Safe Fast Entrypoint -> aliases strict 0-diff bot_v2_clean.js (0.0 Elo loss, 1.08x-1.43x lossless speedup)
// Why no U/V pruning: 2,250-game V2 10-bot RR proved U12V6 drops -51.8 Elo and even U24V9 drops -29.0 Elo
// (because activeU is sorted by bullet safety first, slicing cuts tactical bank/flank candidates at the tail),
// while strict 0-diff bot_v2_clean.js already beats V2_SCAN_ONLY in speed (13.53ms vs 13.83ms) with 0 Elo drop.
import botV2Clean from './bot_v2_clean.js';

export default {
  ...botV2Clean,
  id: 'v2_fast',
  name: 'V2-Fast (0-Diff Optimal)',
};
