# The connection to the Pi, shared by setup.sh and upload.sh. Asks for the Pi's password once, then stays open for 8 hours.
ROBOT=${ROBOT:-robot@robot.local}
robot() {
	ssh -o ControlMaster=auto -o ControlPath="$HOME/.ssh/air-%C" -o ControlPersist=8h -o ConnectTimeout=8 \
		-o ServerAliveInterval=5 -o ServerAliveCountMax=3 "$@"
}
mkdir -p "$HOME/.ssh" && chmod 700 "$HOME/.ssh"
