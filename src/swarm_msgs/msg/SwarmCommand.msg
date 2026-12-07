uint8 JOIN=1
uint8 LEAVE=2
uint8 GOTO=3            # SOLO drone only: go to target

uint8 SET_FORMATION=4   # drone_id=0: whole swarm. formation: "kare" (square) | "ok" (arrowhead) | "cizgi" (line)
uint8 AUTO_FORMATION=5  # drone_id=0: hand the formation back to the mission.yaml programme

uint8 RETURN_HOME=6      # drone_id=0: end the mission, every drone returns to its own takeoff point and lands

uint8 drone_id          # addressee of the command (0: everyone; formation commands only)
uint8 command
float64[3] target       # GOTO: [north, east, altitude] metres, relative to the mission origin
string formation
float64 stamp          # for formation commands: sender's time (unix s); the newest stamp wins
