# 3. Results go over MQTT to a Grafana dashboard

- Status: accepted
- Date: 2026-11-04, updated 2026-11-20 and 2026-12-17

## Context

The physiotherapist needs to see results across sessions, not only live values. The course introduces MQTT and Docker Compose (Mosquitto broker, data recorder, web page). ROS 2 topics are not a good interface for a dashboard outside the robot system.

## Decision

A bridge node publishes one JSON message per walk to an MQTT broker. A Docker Compose stack on the laptop stores and shows them:

- Eclipse Mosquitto as the MQTT broker
- Telegraf subscribes to the MQTT topics and writes to InfluxDB
- InfluxDB 1.8 stores the results over time
- Grafana shows the physiotherapist dashboard: numbers per walk, and trends across sessions

The broker and the database have no logins: the stack runs on the local network only, and the repository then holds no passwords.

## Consequences

- The dashboard is decoupled from ROS 2: anything that speaks MQTT can feed it.
- Anyone on the local network can send results to the broker and read the database. Fine for the lab; a home product would need logins.
- Each result is stored at the time it reaches the broker, on the laptop's clock, so a wrong clock on the robot does not move it in time.
- Uses widely used monitoring tools instead of a custom web page.
- The numbers of a session are worked out in Grafana from its walks, so there is no message per session.
- Four containers to configure; all run on the laptop, not on the robot.
- The video is not on the dashboard: it stays in the recording on the laptop.
- Messages carry an anonymised patient ID only, and the data stays on the local network.

## Alternatives considered

- **Node-RED dashboard** (taught in the course): faster to build, weaker for history and trends.
- **Course pattern with a CSV recorder and Flask**: simple, but we would have to build charts by hand.
- **InfluxDB 2**: newer, but it needs an admin password and a token, which would have to be kept out of the repository.
