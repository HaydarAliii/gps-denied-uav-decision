#!/bin/bash
# Runs a long series in a wsl.exe independent of the Claude session (27.12: under memory pressure Claude Code closed
# its background shell and the series stopped halfway). From Windows: Start-Process wsl ... bash <this file> [script] [log]
B=${1:-data_batch.sh}; L=${2:-batch.log}
bash ~/GP/tools/measurement/$B > ~/GP/data_collection/$L 2>&1
