// V1 Fast Pareto Bot (200 ext WR 77.5% vs #1 74.5%, SK 0.0%, 100 H2H W50/L46/D4, -36.3% shuffled / -47.8% solo)
import { createV1ModularBot } from './v1/runner.js';

export default createV1ModularBot({
  id: 'v1_fast',
  name: 'V1-Fast (Pareto F3-Bal)',
  quietGate: true, quietP2: 60, nonCqbScale: 0.40,
  detPly2Nodes: 260, detPly3Nodes: 60, K1: 7, E1: 5, mmMaxU: 20,
  rayCount: 108, shotEvalTop: 8, pincerTop: 2, farScanPeriod: 4,
});
