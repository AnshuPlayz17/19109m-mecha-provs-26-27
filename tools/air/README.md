# Wi-Fi for the robot (practice only)

A small computer (Raspberry Pi) rides on the robot, plugged into the brain's micro USB. It uploads code and collects the
runs, over Wi-Fi. **Take it off for inspection and matches.**

    laptop  --Wi-Fi-->  Pi  --USB cable-->  brain

## Parts
- Raspberry Pi Zero 2 W and a microSD card for it (it stays in the Pi)
- micro USB OTG adapter + a micro USB **data** cable (Pi's port marked USB -> brain)
- small USB power bank + cable (Pi's port marked PWR). Don't power it from the robot battery.

## Set up (once)
1. Raspberry Pi Imager: Raspberry Pi OS Lite (64-bit). In its settings: hostname `robot`, user name `robot`, your own
   password, your Wi-Fi, and SSH on.
2. Plug everything in, wait two minutes, then on the laptop: `sh tools/air/setup.sh`

## Every practice
- Upload: `sh tools/air/upload.sh` (`--after run` starts the program right away). It asks for the password once a day.
- Runs: open <http://robot.local:8000> and leave it open. New runs show up by themselves.
- To keep or send the runs: <http://robot.local:8000/runs.csv>. Older ones are on the Pi in `air/runs`.

## No Wi-Fi at the practice field?
The Pi can make its own. Once, on the Pi (`ssh robot@robot.local`):

    sudo nmcli device wifi hotspot ifname wlan0 con-name own ssid robot
    sudo nmcli connection modify own connection.autoconnect yes connection.autoconnect-priority -10
    nmcli device wifi show-password

The first line cuts the connection you're on: join the new `robot` Wi-Fi to go on, so run it with a screen on the Pi.
Then it uses your normal Wi-Fi when it sees it, and makes its own when it doesn't. The laptop has no internet meanwhile.

## If it doesn't work
- `Could not resolve hostname`: the laptop and the Pi aren't on the same Wi-Fi (school Wi-Fi often blocks this).
- `No v5 ports`: brain off, or the cable only charges.
- What the Pi is doing: `ssh robot@robot.local journalctl -u robot-runs -n 20`
- The Pi's Wi-Fi and the robot radio share 2.4 GHz: mount the Pi away from the radio.
