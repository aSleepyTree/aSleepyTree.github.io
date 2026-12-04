// OOD Fast Pareto Bot (240 ext across 15w WR 32.9% vs #1 32.1%, SK 0.4%, 120 H2H W41/L30/D49, -25.5% 15w solo / -16.9% shuffled)
import { createOodBot } from './ood/ood_clean.js?v=2';

export default createOodBot({
  id: 'ood_fast',
  name: 'OOD-Fast (Pareto F2-Bal)',
  rayCount: 180, shotEvalTop: 12, stage1HalfK: 7, beamWidths: [8, 5], quietScanPeriod: 2,
});
