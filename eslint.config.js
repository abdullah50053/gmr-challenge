// ESLint config. The key rule is the TRUTH/PIPELINE FIREWALL (challenge Rules 7 and 12):
// code under src/pipeline (and src/common, src/hw) must never import from src/truth,
// and must never touch the filesystem (so it can never open the object STL).
import tseslint from 'typescript-eslint';

const firewall = {
  patterns: [
    { group: ['**/truth', '**/truth/**'], message: 'FIREWALL: pipeline/common/hw code may not import truth/ (object ground truth).' },
  ],
  paths: [
    { name: 'fs', message: 'FIREWALL: pipeline code may not do file I/O.' },
    { name: 'node:fs', message: 'FIREWALL: pipeline code may not do file I/O.' },
    { name: 'fs/promises', message: 'FIREWALL: pipeline code may not do file I/O.' },
    { name: 'node:fs/promises', message: 'FIREWALL: pipeline code may not do file I/O.' },
  ],
};

export default tseslint.config(
  ...tseslint.configs.recommended,
  {
    rules: {
      '@typescript-eslint/no-explicit-any': 'off',
      '@typescript-eslint/no-unused-vars': ['warn', { argsIgnorePattern: '^_' }],
    },
  },
  {
    files: ['src/pipeline/**/*.ts', 'src/common/**/*.ts', 'src/hw/**/*.ts'],
    rules: { 'no-restricted-imports': ['error', firewall] },
  },
);
