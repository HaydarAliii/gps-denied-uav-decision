#!/bin/bash
# R and the ordinal package (clmm) for the stage 6 analysis, without sudo (29.12.2026).
# micromamba is a single file, under ~/gp_packages/micromamba. Environment ~/gp_packages/r_env. Packages from conda-forge.
set -e
M=~/gp_packages/micromamba; mkdir -p $M ~/gp_packages/downloads
cd ~/gp_packages/downloads
[ -x $M/bin/micromamba ] || { curl -Ls https://micro.mamba.pm/api/micromamba/linux-64/latest -o micromamba.tar.bz2; tar -xjf micromamba.tar.bz2 -C $M bin/micromamba; }
$M/bin/micromamba --version
export MAMBA_ROOT_PREFIX=$M/root
[ -x ~/gp_packages/r_env/bin/Rscript ] || $M/bin/micromamba create -y -p ~/gp_packages/r_env -c conda-forge r-base r-ordinal
~/gp_packages/r_env/bin/Rscript -e 'library(ordinal); cat("ordinal", as.character(packageVersion("ordinal")), R.version.string, "\n")'
