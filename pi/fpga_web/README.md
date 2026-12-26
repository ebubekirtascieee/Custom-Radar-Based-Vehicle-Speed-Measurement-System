# Basys 3 programmer (Raspberry Pi)

A small web page on the Pi that the Basys 3 is plugged into: upload a `.bit`/`.bin` from Vivado and load it
into the FPGA (SRAM, temporary) or write it to the SPI flash (permanent, verified). It can also detect
the board, reboot it from flash, back up the whole flash, and it keeps a history of every upload with its SHA-256.

## Setup on the Pi (once)

    sudo apt install openfpgaloader python3-flask
    # user must be able to open the board's USB device without sudo; openFPGALoader's udev rules do that:
    #   /usr/lib/udev/rules.d/99-openfpgaloader.rules (from the package), then replug the board
    git clone https://github.com/ebubekirtascieee/Custom-Radar-Based-Vehicle-Speed-Measurement-System.git
    cd Custom-Radar-Based-Vehicle-Speed-Measurement-System/pi/fpga_web
    FPGA_WEB_PASSWORD=choose-one python3 app.py

Open `http://<pi address>:8080` from a computer on the same network.

## Use

1. **Back up the flash first** (button "Back up flash"); the backup is the way back to the old design.
2. Test a new build with **Load to FPGA (SRAM)**. A power cycle brings back the design in flash.
3. When it works, **Write to flash**.

Settings (environment variables): `FPGA_WEB_PORT` (8080), `FPGA_WEB_DIR` (uploads/backups, default `./data`),
`FPGA_WEB_BOARD` (`basys3`), `FPGA_WEB_OFL` (openFPGALoader path), `FPGA_WEB_PASSWORD` (empty = no login).

Run it at boot (optional), as the normal user:

    mkdir -p ~/.config/systemd/user
    cat > ~/.config/systemd/user/fpga-web.service <<'UNIT'
    [Unit]
    Description=Basys 3 programmer
    [Service]
    WorkingDirectory=%h/Custom-Radar-Based-Vehicle-Speed-Measurement-System/pi/fpga_web
    Environment=FPGA_WEB_PASSWORD=choose-one
    ExecStart=/usr/bin/python3 app.py
    Restart=on-failure
    [Install]
    WantedBy=default.target
    UNIT
    systemctl --user enable --now fpga-web
    sudo loginctl enable-linger $USER     # keep it running without a login session

Only one board operation runs at a time. The page is plain HTTP for the lab network; don't expose it
to the internet.
