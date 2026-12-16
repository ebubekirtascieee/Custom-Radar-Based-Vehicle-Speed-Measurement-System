#!/bin/sh
# Simulate Spectrum_Tx + telemetry glue with iverilog and check the UART bytes.
set -e
cd "$(dirname "$0")"
R=../rtl
iverilog -g2005 -Wall -o tb_spectrum_tx.vvp tb_spectrum_tx.v $R/Spectrum_Tx.v $R/Tx_HIL_Parser.v $R/UART_Controller.v
vvp -n tb_spectrum_tx.vvp >/dev/null
python3 check_spectrum_tb.py tb_spectrum_tx.bytes
