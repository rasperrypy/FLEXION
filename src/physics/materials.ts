/**
 * Effective structural materials for the AeroFlex lattice.
 *
 * Members are lumped axial elements. `area` is set per beam and combined with
 * `E` to get EA stiffness. Thin skins use a lower compression yield factor to
 * represent local buckling before material failure (NACA TN 786).
 */
export type MaterialName =
  | 'carbonSpar'
  | 'carbonSkin'
  | 'rib'
  | 'frame'
  | 'stringer'
  | 'joint'
  | 'gear';

export interface MaterialDef {
  name: MaterialName;
  label: string;
  E: number; // Pa, effective axial modulus
  yieldStress: number; // Pa, tension yield
  ultimateStress: number; // Pa, tension ultimate
  hardening: number; // Pa, linear hardening modulus
  failureStrain: number; // accumulated plastic strain at ductile failure
  compressionYieldFactor: number;
  compressionUltimateFactor: number;
  fatigueLimitFraction: number; // fraction of ultimate below which no fatigue damage accrues
  fatigueRate: number; // damage per full cycle at peak = ultimate
  fatigueExponent: number;
  damping: number; // relative axial velocity removed per substep
  density: number; // kg/m^3, informational
  color: number; // debug line color
}

export const MATERIALS: Record<MaterialName, MaterialDef> = {
  carbonSpar: {
    name: 'carbonSpar',
    label: 'CFRP spar cap',
    E: 118e9,
    yieldStress: 860e6,
    ultimateStress: 1280e6,
    hardening: 3.5e9,
    failureStrain: 0.013,
    compressionYieldFactor: 0.74,
    compressionUltimateFactor: 0.82,
    fatigueLimitFraction: 0.38,
    fatigueRate: 0.006,
    fatigueExponent: 5,
    damping: 0.006,
    density: 1580,
    color: 0x1a1d24,
  },
  carbonSkin: {
    name: 'carbonSkin',
    label: 'CFRP sandwich skin',
    E: 48e9,
    yieldStress: 270e6,
    ultimateStress: 410e6,
    hardening: 0.9e9,
    failureStrain: 0.018,
    compressionYieldFactor: 0.5,
    compressionUltimateFactor: 0.62,
    fatigueLimitFraction: 0.32,
    fatigueRate: 0.014,
    fatigueExponent: 4.5,
    damping: 0.009,
    density: 980,
    color: 0x7f8fa3,
  },
  rib: {
    name: 'rib',
    label: 'Composite rib',
    E: 58e9,
    yieldStress: 330e6,
    ultimateStress: 470e6,
    hardening: 1.1e9,
    failureStrain: 0.022,
    compressionYieldFactor: 0.72,
    compressionUltimateFactor: 0.8,
    fatigueLimitFraction: 0.34,
    fatigueRate: 0.011,
    fatigueExponent: 4.8,
    damping: 0.007,
    density: 1350,
    color: 0x4f9fb8,
  },
  frame: {
    name: 'frame',
    label: 'Aluminium frame',
    E: 72e9,
    yieldStress: 330e6,
    ultimateStress: 470e6,
    hardening: 1.2e9,
    failureStrain: 0.065,
    compressionYieldFactor: 0.78,
    compressionUltimateFactor: 0.86,
    fatigueLimitFraction: 0.36,
    fatigueRate: 0.008,
    fatigueExponent: 5,
    damping: 0.008,
    density: 2810,
    color: 0x9db3c8,
  },
  stringer: {
    name: 'stringer',
    label: 'Aluminium stringer',
    E: 72e9,
    yieldStress: 295e6,
    ultimateStress: 420e6,
    hardening: 0.9e9,
    failureStrain: 0.052,
    compressionYieldFactor: 0.6,
    compressionUltimateFactor: 0.72,
    fatigueLimitFraction: 0.34,
    fatigueRate: 0.01,
    fatigueExponent: 4.8,
    damping: 0.008,
    density: 2810,
    color: 0xa9bfd3,
  },
  joint: {
    name: 'joint',
    label: 'Steel root fitting',
    E: 190e9,
    yieldStress: 920e6,
    ultimateStress: 1180e6,
    hardening: 2.6e9,
    failureStrain: 0.04,
    compressionYieldFactor: 0.9,
    compressionUltimateFactor: 0.94,
    fatigueLimitFraction: 0.4,
    fatigueRate: 0.004,
    fatigueExponent: 5.5,
    damping: 0.006,
    density: 7850,
    color: 0xffb347,
  },
  gear: {
    name: 'gear',
    label: 'Spring-steel strut',
    // Effective lumped spring-steel member: compliant enough to give visible
    // oleo-like travel, while its stress scale breaks on a hard landing.
    E: 6.0e9,
    yieldStress: 580e6,
    ultimateStress: 860e6,
    hardening: 260e6,
    failureStrain: 0.22,
    compressionYieldFactor: 0.86,
    compressionUltimateFactor: 0.9,
    fatigueLimitFraction: 0.45,
    fatigueRate: 0.0015,
    fatigueExponent: 6,
    damping: 0.07,
    density: 7850,
    color: 0xe06b3c,
  },
};

export const MATERIAL_LIST = Object.values(MATERIALS);
