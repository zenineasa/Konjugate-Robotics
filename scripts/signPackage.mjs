/* Copyright © 2026 Zenin Easa Panthakkalakath */

// Signs the built toolbox in out/ under the konjugate.robotics namespace prefix (reserved in Konjugate core's
// registry/, see that repository's docs/registry.md). The private keys never live in this repository; they are read
// from environment variables, so they can come from CI secrets (see .github/workflows/release.yml) or local,
// gitignored files (.keys/) for a manual release build.
//
// Usage: ROBOTICS_SIGNING_ECDSA_P521_KEY="$(cat ecdsa-p521.private.pem)" \
//        ROBOTICS_SIGNING_ML_DSA_87_KEY="$(cat ml-dsa-87.private.pem)" node scripts/signPackage.mjs
// (the two keys core's scripts/generateSigningKeys.mjs makes; a package is signed with both, post-quantum).

import { readFile, readdir, writeFile } from 'node:fs/promises';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';
import { currentArchiveName } from './installDev.mjs';
import { konjugateModule, roboticsRoot } from './konjugatePaths.mjs';

const { signPackageArchive } = await import(pathToFileURL(konjugateModule('src/packageArchive.mjs')));

const privateKeys = [process.env.ROBOTICS_SIGNING_ECDSA_P521_KEY, process.env.ROBOTICS_SIGNING_ML_DSA_87_KEY];
if (!privateKeys.every(Boolean)) throw new Error('ROBOTICS_SIGNING_ECDSA_P521_KEY and ROBOTICS_SIGNING_ML_DSA_87_KEY must both be set: a package is signed with both. See docs/registry.md in the Konjugate core repository for how the keys are made and registered.');

// The build of the current version only: out/ may keep earlier ones.
const outputDirectory = join(roboticsRoot, 'out');
const { version } = JSON.parse(await readFile(join(roboticsRoot, 'package.json'), 'utf8'));
const { addonId } = JSON.parse(await readFile(join(roboticsRoot, 'packages', 'toolbox', 'addon.json'), 'utf8'));
const name = currentArchiveName(await readdir(outputDirectory).catch(() => []), addonId, version);
if (!name) throw new Error(`No build of ${addonId} ${version} in ${outputDirectory}; run npm run build first.`);
const path = join(outputDirectory, name);
await writeFile(path, signPackageArchive(await readFile(path), { privateKeys, prefix: 'konjugate.robotics' }));
console.log(`Signed ${name}`);
