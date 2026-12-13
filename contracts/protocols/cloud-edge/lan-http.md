# ESP32 to server over plain HTTP (first iterations)

Status: PROPOSED, version 0. This is the transport for the laptop server now, and for Vercel and Huawei Cloud later.

## Why plain HTTP and not MQTT for now

The server will move from the laptop to Vercel and then to Huawei Cloud. Vercel runs short lived functions. It cannot keep an MQTT connection open for a printer. Plain HTTP requests work on the laptop, on Vercel and on Huawei Cloud without changes to the ESP32 code except the address. MQTT stays an option later (see mqtt-and-https.md).

The ESP32 always starts the conversation. The server never calls the ESP32.

## Endpoints used by the ESP32

Base address: `http://<laptop-ip>:8080` for now. It is a setting on the ESP32, not hard coded. Later it becomes an https address.
Every request body and response body that carries a message uses the Envelope from contracts/schemas/envelope.schema.json.

| Method and path | Purpose | Body | Answer |
|-|-|-|-|
| GET `/healthz` | Probe. Sets the CLOUD_OK flag. | none | 200 and `{"ok": true, "server_time": <ms>}` |
| POST `/device/v1/telemetry` | Periodic readings, every 2 seconds | telemetry envelope | 200 and `{"ack_seq": <n>, "server_time": <ms>}` |
| POST `/device/v1/events` | Faults and job progress reports | fault or event envelope | 200 and `{"ack_seq": <n>}` |
| GET `/device/v1/commands?after=<cmd_seq>&wait=<s>` | Ask for commands waiting for this printer | none | 200 and `{"commands": [command envelopes]}`, empty list if none |
| POST `/device/v1/acks` | Answer to a command | acknowledgement envelope | 200 and `{"ack_seq": <n>}` |

Command waiting: `wait` is the number of seconds the server may hold the request open when there is nothing to send, at most 20.
On the laptop use `wait=20`. On Vercel use `wait=0` and ask again every 2 seconds.

## Rules

1. Every request carries the headers `X-Device-Id` and `Authorization: Bearer <device key>`. The device key is not the pairing password.
2. Commands also carry the `mac` field, so a command can be trusted even if it passed through other hands.
3. Every answer from the server carries the header `X-Server-Time` in milliseconds, so the ESP32 can set its clock even without internet time.
4. The server drops a message it has already seen, using device_id and seq. A repeat gets the same 200 answer. Sending twice is always safe.
5. Body size limit is 4 KB. Telemetry is about 600 bytes.
6. If a request fails the ESP32 waits 1, 2, 4, 8 seconds and so on up to 30 seconds, with a small random extra, then tries again. It keeps the newest telemetry and drops the oldest. It never drops a fault event.
7. A 401 means the device key is wrong. The ESP32 stops retrying fast, raises a WARNING and tries again in 60 seconds.
8. This stage uses plain HTTP, only on a network you trust (your phone hotspot). Before the server leaves the laptop, the address must become https.

## The browser side

The browser uses contracts/api/openapi.yaml. On the laptop the progress stream is a server sent event stream. On Vercel a long stream is not reliable, so the browser asks `GET /v1/printers/{printerId}/status` every 2 seconds instead. The reading is the same, only the delivery changes.
