# Gateway command protocol

This page follows one command from the host PC, through the USB gateway and over the
radio to a sensor node, and then follows the answer back. For each stage it shows the
bytes on the wire, what that stage checks, and when it replies with an ACK or a NACK.

```text
 ┌────────────┐   USB CDC-ACM    ┌──────────────┐   nRF24 radio    ┌────────────┐
 │    Host    │ ───────────────▶ │   Gateway    │ ───────────────▶ │  rx_node   │
 │ (PC, Rust) │ ◀─────────────── │ gateway_node │ ◀─────────────── │  rx_node   │
 └────────────┘   host frames    └──────────────┘   radio frames   └────────────┘
 node-orchestrator                 examples/gateway_node.rs          examples/rx_node.rs
```

| Stage | Code | Talks |
|---|---|---|
| Host | `node-orchestrator/src/client.rs`, `protocol.rs` | Host frames over USB |
| Gateway | `examples/gateway_node.rs`, `src/channel/mod.rs`, `src/protocol/link.rs` (`Gateway`) | Host frames on USB, radio frames on the nRF24 |
| Node | `examples/rx_node.rs`, `src/protocol/link.rs` (`Node`) | Radio frames |

Numbers in byte diagrams are hex unless noted. Multi-byte integers are big-endian.

## Contents

1. [Three different "ACKs"](#1-three-different-acks)
2. [Commands](#2-commands)
3. [Stage 1: the host builds a request](#3-stage-1-the-host-builds-a-request)
4. [Stage 2: the gateway checks the request](#4-stage-2-the-gateway-checks-the-request)
5. [Stage 3: the gateway sends it over the radio](#5-stage-3-the-gateway-sends-it-over-the-radio)
6. [Stage 4: the node handles it](#6-stage-4-the-node-handles-it)
7. [Stage 5: the response comes back over the radio](#7-stage-5-the-response-comes-back-over-the-radio)
8. [Stage 6: the gateway replies to the host](#8-stage-6-the-gateway-replies-to-the-host)
9. [Stage 7: the host reads the reply](#9-stage-7-the-host-reads-the-reply)
10. [Every ACK and NACK condition](#10-every-ack-and-nack-condition)
11. [Worked example: `GetTelemetry` from node 1](#11-worked-example-gettelemetry-from-node-1)
12. [Limits and timings](#12-limits-and-timings)
13. [Changing the protocol](#13-changing-the-protocol)

---

## 1. Three different "ACKs"

The word ACK means three unrelated things in this system. Keep them apart:

| Name in this doc | Where | What it is |
|---|---|---|
| **Host ACK / NACK** | USB, gateway → host | Reply frame with command byte `80` (ACK) or `81` (NACK). This is the only kind of ACK the host sees. |
| **Radio auto-ack** | nRF24 hardware | The receiving radio chip confirms each radio frame by itself. If none arrives, the sender's chip retransmits (up to 15 times). |
| **Link NACK** | Radio, gateway → node | A link-layer message (`MsgType::Nack`) listing response fragments the gateway is missing, so the node resends only those. |

A radio auto-ack only means a node's radio chip received a frame. It doesn't mean the
node understood or handled the command. Whether the command succeeded is reported by
the `NodeStatus` byte in the node's response ([section 6](#6-stage-4-the-node-handles-it)),
which the gateway turns into a host ACK or NACK.

## 2. Commands

The same command byte goes from the host through the gateway to the node without being
changed. It's defined in `src/command/mod.rs` (`Command`) and copied in
`node-orchestrator/src/protocol.rs`.

| Byte | Command | Data sent | Node's result on success |
|---|---|---|---|
| `00` | `GetTelemetry` | none | 8 bytes: `[temp_c: f32][humidity: f32]` |
| `01` | `GetTemp` | none | 4 bytes: `[temp_c: f32]` |
| `02` | `GetHumidity` | none | 4 bytes: `[humidity: f32]` |
| `03` | `GetGpsCord` | none | `rx_node` has no GPS, so it returns `Unsupported` |
| `04` | `Ping` | none | 0 bytes (an empty ACK means "I'm alive") |
| any other | `UnknownCommand` | — | Rejected (see [section 10](#10-every-ack-and-nack-condition)) |

`UnknownCommand` (`FF` in the enum) is only the firmware's name for "a byte that isn't a
command". It's never sent.

---

## 3. Stage 1: the host builds a request

**Code:** `node-orchestrator/src/protocol.rs` → `encode_request()`, called by
`GatewayClient::request()`.

The application gives the client three things: a command, a node id and optional data.

```text
command  = GetTelemetry (00)
node_id  = 01
data     = []            (no command uses data yet)
```

The node id is put first in the payload, and a 4-byte header goes in front:

```text
 Host frame (host → gateway)

 ┌───────┬─────────────────┬─────────┬─────────┬──────────────────┐
 │ MAGIC │ PAYLOAD_LEN     │ COMMAND │ NODE_ID │ DATA ...         │
 │  A5   │ u16, big-endian │  1 byte │  1 byte │ 0..255 bytes     │
 └───────┴─────────────────┴─────────┴─────────┴──────────────────┘
  byte 0   bytes 1-2         byte 3    └──────── payload ─────────┘
                                         PAYLOAD_LEN = 1 + len(DATA)
```

- `MAGIC` (`A5`) marks the start of a frame.
- `PAYLOAD_LEN` counts every byte after the 4-byte header, **including the node id**.
- The payload can be at most 256 bytes (`MAX_PAYLOAD`), so `DATA` can be at most 255.
  If it's longer, `encode_request` refuses and the host gets
  `ClientError::RequestTooLarge` without anything being sent.

`GetTelemetry` for node 1 becomes:

```text
 [A5, 00 01, 00, 01]
  │   │      │   └─ node id 1
  │   │      └───── command GetTelemetry
  │   └──────────── payload length 1
  └──────────────── magic
```

The host writes the frame to the USB serial port, then waits for exactly one reply frame
([section 9](#9-stage-7-the-host-reads-the-reply)).

When the host opens the port (`GatewayClient::open`), it turns DTR on and clears any old
bytes. The gateway only starts reading once DTR is on (`wait_connection`).

---

## 4. Stage 2: the gateway checks the request

**Code:** `src/channel/mod.rs` → `read_frame()` and `wait_for_command()`;
`examples/gateway_node.rs` → `serve_commands()`.

The gateway reads the frame from USB and checks it step by step. **Every frame gets
exactly one reply.** If a check fails, the gateway replies with a host NACK and goes back
to waiting. Nothing goes out over the radio.

```text
 read 4-byte header
     │
     ├─ byte 0 != A5 ?                   ──▶ NACK MalformedFrame (05)
     ├─ PAYLOAD_LEN > 256 ?              ──▶ NACK MalformedFrame (05)
     │
 read PAYLOAD_LEN payload bytes
     │
     ├─ COMMAND not in the table ?       ──▶ NACK UnknownCommand (01)
     ├─ payload empty (no node id) ?     ──▶ NACK UnknownNode    (03)
     ├─ NODE_ID not in RX_NODES ?        ──▶ NACK UnknownNode    (03)
     │
     ▼
 forward to the node (stage 3)
```

`RX_NODES` is in `src/lib.rs`. Checking the node id here means a request to a node that
doesn't exist fails at once, instead of after every radio retry.

If the gateway rejects an oversized `PAYLOAD_LEN`, it doesn't read the payload bytes that
follow. They stay in the USB stream, so the next few reads start in the wrong place and
also fail the `MAGIC` check (one NACK each) until the stream lines up again. The host
never sends such a frame, because `encode_request` refuses it first.

Once the checks pass, the gateway **removes the node id** and uses it as the radio
destination. The radio request is the command followed by the data:

```text
 host payload     [NODE_ID, DATA ...]
                       │        │
                       │        └────────────┐
 radio request    dst = NODE_ID   [COMMAND, DATA ...]
```

For the example: destination `01`, radio request `[00]`.

---

## 5. Stage 3: the gateway sends it over the radio

**Code:** `src/protocol/link.rs` → `Gateway::request()`; `src/protocol/fragment.rs` →
`Fragmenter`; `src/protocol/frame.rs` → `Header`.

### 5.1 Message: payload + CRC

The link layer calls the radio request a **message**. It adds a CRC-16/CCITT-FALSE
(initial value `FFFF`, polynomial `1021`, big-endian) computed over the payload:

```text
 message = [COMMAND, DATA ..., CRC_HI, CRC_LO]
```

The CRC covers the whole message, even when it's split across several radio frames.
That catches errors the per-frame hardware CRC can't, such as a fragment from an old
request being mixed in.

### 5.2 Fragments: cut to fit the radio

An nRF24 frame holds at most 32 bytes (the MTU). Each radio frame starts with a 5-byte
header, which leaves 27 bytes for the message. The message is cut into 27-byte pieces
called **fragments**, each sent in its own radio frame:

```text
 Radio frame (both directions)

 ┌─────┬─────┬────────────┬─────┬────────────┬──────────────────────┐
 │ DST │ SRC │ TYPE│FLAGS │ SEQ │ FRAG_INDEX │ FRAGMENT DATA ...    │
 │ u8  │ u8  │ 4b  │ 4b   │ u8  │ u8 (0..31) │ 1..27 bytes          │
 └─────┴─────┴────────────┴─────┴────────────┴──────────────────────┘
  byte 0 byte 1   byte 2    byte 3   byte 4      bytes 5..31
```

| Field | Meaning |
|---|---|
| `DST` | Node the frame is for. The gateway is `00`. |
| `SRC` | Node that sent it. |
| `TYPE` | High 4 bits: `1` = Request, `2` = Response, `3` = Link NACK. |
| `FLAGS` | Low 4 bits: bit 0 = `MORE_FRAGMENTS`. It's set on every fragment except the last. |
| `SEQ` | Transaction number. The gateway adds 1 for each new request (wrapping at 255). The response uses the same `SEQ`. |
| `FRAG_INDEX` | Position of this fragment in the message, from 0. |

Every fragment except the last is exactly 27 bytes. That way the receiver can put
fragment `i` at byte `i × 27` of the message, in any order. A message can have at most
32 fragments.

A 1-byte request is short enough for one fragment:

```text
 message      [00, E1, F0]                         (command 00 + CRC E1F0)

 radio frame  [01, 00, 10, SEQ, 00, 00, E1, F0]
               │   │   │   │    │   └──────────── fragment data = whole message
               │   │   │   │    └──────────────── fragment 0
               │   │   │   └───────────────────── this request's seq
               │   │   └───────────────────────── type 1 (Request), no MORE flag = last
               │   └───────────────────────────── from the gateway (00)
               └───────────────────────────────── to node 01
```

A longer message is split up. For example, a 100-byte payload becomes 102 bytes with
its CRC:

```text
 frag 0  [hdr MORE, idx 0]  message[  0.. 27]
 frag 1  [hdr MORE, idx 1]  message[ 27.. 54]
 frag 2  [hdr MORE, idx 2]  message[ 54.. 81]
 frag 3  [hdr last, idx 3]  message[ 81..102]   (19 payload bytes + 2 CRC bytes)
```

### 5.3 Hardware delivery

Each node has its own 5-byte hardware address, made from its node id
(`nrf24_address`). Only the addressed node's chip receives the frame and sends a
radio auto-ack. If no auto-ack arrives, the chip retransmits up to 15 times (about
1.5 ms apart). If it still fails, `transmit` returns `NoAck`.

The link layer doesn't treat `NoAck` as an error. It counts the fragment as lost and
lets the retry logic below recover it.

### 5.4 Gateway retries

After sending, the gateway waits for the response:

```text
 send the whole request (attempt 1)
     │
     ▼
 wait up to 100 ms for the first response fragment ──── nothing arrives ───┐
     │                                                                     │
     ▼ fragments arrive                                                    │
 wait up to 30 ms between fragments ───── gap, some missing ───┐          │
     │                                                          ▼          ▼
     ├─ all fragments, CRC ok ──▶ success (stage 6)    send Link NACK   resend the
     │                                                 listing missing   whole request
     └─ all fragments, CRC bad ──▶ discard, resend      fragments          │
                                   whole request           │               │
                                                           └──── retry ────┘
                                       after 3 retries (4 attempts in total):
                                       give up ──▶ host NACK NodeUnreachable (04)
```

A **Link NACK** is a one-fragment message. Its payload is a 4-byte bitmap, where bit `i`
set means "I'm missing response fragment `i`", followed by the usual CRC:

```text
 Link NACK frame  [NODE, 00, 30, SEQ, 00, b3, b2, b1, b0, CRC_HI, CRC_LO]
                                  │         └── u32 missing-fragment bitmap ──┘
                                  └─ type 3 (Link NACK)
```

Each resent request and each Link NACK counts as one retry. Frames that don't match
(wrong `SRC`, wrong `SEQ`, not a Response) are ignored.

---

## 6. Stage 4: the node handles it

**Code:** `src/protocol/link.rs` → `Node::poll()`; `examples/rx_node.rs` →
`build_response()`.

### 6.1 Link layer: putting the request back together

`Node::poll` handles one radio frame per call:

```text
 receive frame
     │
     ├─ shorter than 5 bytes, or unknown TYPE    ──▶ ignore
     ├─ DST != this node, or SRC != gateway (00) ──▶ ignore
     │
     ├─ TYPE = Link NACK ──▶ resend the listed response fragments from the cache
     │
     └─ TYPE = Request ──▶ add the fragment to the reassembler
            │
            ├─ fragment malformed (bad length/index) ──▶ ignore
            ├─ more fragments still to come            ──▶ wait for them
            ├─ complete, but CRC wrong                 ──▶ ignore (the gateway will retry)
            │
            ├─ SEQ same as the cached response ──▶ resend the cached response
            │                                       (the handler is NOT run again)
            └─ new SEQ ──▶ run build_response(), cache the result, send it
```

The node never sends anything unless the gateway asked, so nodes can't collide with
each other. Anything malformed is ignored silently, because the gateway's retries
recover from it.

The **cache** is what makes retries safe. If the node's response was lost, the gateway
sends the same request again with the same `SEQ`. The node sends back the response it
already built instead of running the command twice.

### 6.2 Application: `build_response`

The handler receives the reassembled request without its CRC:

```text
 request  [COMMAND, DATA ...]
```

It always replies with a **status byte** followed by the result:

```text
 Node response

 ┌────────────┬─────────────────────┐
 │ NODE_STATUS│ RESULT ...          │
 │   1 byte   │ only when status=00 │
 └────────────┴─────────────────────┘
```

The radio link has no way to say "error" by itself: every answer is just a Response
message. The status byte is how the node reports a command it couldn't carry out.

| Status | Name | When `rx_node` sends it | Result bytes |
|---|---|---|---|
| `00` | `Ok` | `GetTelemetry`, `GetTemp`, `GetHumidity`, `Ping` | Result from the table in [section 2](#2-commands) (`Ping`: none) |
| `01` | `UnknownCommand` | The command byte isn't one it knows, or the request is empty | none |
| `02` | `Unsupported` | It knows the command but can't do it (`GetGpsCord`: no GPS). Also sent if the result doesn't fit the response buffer. | none |

Examples:

```text
 GetTelemetry  →  [00, 41 AC 00 00, 42 21 00 00]     Ok, 21.5 °C, 40.25 %
 Ping          →  [00]                               Ok, no result
 GetGpsCord    →  [02]                               Unsupported
 byte 7F       →  [01]                               UnknownCommand (see below)
```

The gateway rejects command bytes it doesn't know before they reach the radio
([section 4](#4-stage-2-the-gateway-checks-the-request)). A node therefore only sees an
unknown command when the gateway's firmware knows a command that the node's firmware
doesn't.

`rx_node` answers from a `Telemetry` reading taken just before it started waiting for a
request. The values can therefore be up to about one second old (`POLL_TIMEOUT`).

---

## 7. Stage 5: the response comes back over the radio

The node sends its response the same way the gateway sent the request
([section 5](#5-stage-3-the-gateway-sends-it-over-the-radio)): add a CRC, cut into
fragments, and send each one. The differences are:

- `DST = 00` (the gateway), `SRC` = the node's id
- `TYPE = 2` (Response)
- `SEQ` = the request's `SEQ`

```text
 message      [00, 41, AC, 00, 00, 42, 21, 00, 00, 0C, 17]   (status + 8 bytes + CRC 0C17)

 radio frame  [00, 01, 20, SEQ, 00, 00 41 AC 00 00 42 21 00 00 0C 17]
               │   │   │        │   └──────────── fragment data = whole message
               │   │   │        └──────────────── fragment 0
               │   │   └───────────────────────── type 2 (Response), last fragment
               │   └───────────────────────────── from node 01
               └───────────────────────────────── to the gateway
```

The gateway puts the fragments back together, checks the CRC and removes it. If any
fragments are missing, it sends a Link NACK ([section 5.4](#54-gateway-retries)).

---

## 8. Stage 6: the gateway replies to the host

**Code:** `examples/gateway_node.rs` → `serve_commands()` and `node_result()`;
`src/channel/mod.rs` → `send_response()` and `send_nack()`.

The gateway has either a node response or a failure. It turns that into one host reply:

```text
 Gateway::request result
     │
     ├─ Err (no complete response after 4 attempts) ─▶ NACK NodeUnreachable (04)
     │
     ▼ Ok: node response [NODE_STATUS, RESULT ...]
     │
     ├─ response empty                 ──▶ NACK MalformedResponse (07)
     ├─ NODE_STATUS = 01 UnknownCommand ─▶ NACK UnknownCommand    (01)
     ├─ NODE_STATUS = 02 Unsupported   ──▶ NACK Unsupported       (02)
     ├─ NODE_STATUS any other value    ──▶ NACK MalformedResponse (07)
     │
     ▼ NODE_STATUS = 00 Ok
     │
     ├─ RESULT longer than 256 bytes   ──▶ NACK ResponseTooLarge  (06)
     └─ otherwise                      ──▶ ACK with RESULT as the payload
```

The status byte is removed. The host receives only `RESULT`.

Both kinds of reply use the same 4-byte header as the request:

```text
 Host ACK (gateway → host)

 ┌───────┬─────────────────┬──────┬──────────────────────────┐
 │  A5   │ len(RESULT)     │  80  │ RESULT ...               │
 └───────┴─────────────────┴──────┴──────────────────────────┘

 Host NACK (gateway → host)

 ┌───────┬─────────────────┬──────┬─────────────┐
 │  A5   │ 00 01           │  81  │ NACK_REASON │
 └───────┴─────────────────┴──────┴─────────────┘
```

| `NACK_REASON` | Name | Comes from | Meaning |
|---|---|---|---|
| `01` | `UnknownCommand` | Gateway (stage 2) **or** node (status `01`) | The command byte isn't known |
| `02` | `Unsupported` | Node (status `02`) | The node knows the command but can't do it |
| `03` | `UnknownNode` | Gateway (stage 2) | The node id is missing or not in `RX_NODES` |
| `04` | `NodeUnreachable` | Gateway (stage 3) | No complete, valid response after all retries |
| `05` | `MalformedFrame` | Gateway (stage 2) | Bad `MAGIC` or `PAYLOAD_LEN` over 256 |
| `06` | `ResponseTooLarge` | Gateway (stage 6) | The node's result doesn't fit a host frame |
| `07` | `MalformedResponse` | Gateway (stage 6) | The node's response had no status byte, or an unknown status |

`UnknownCommand` can come from either the gateway or the node. You only see the node's
version if the node's firmware is older than the gateway's, so it doesn't know a command
the gateway accepts.

---

## 9. Stage 7: the host reads the reply

**Code:** `node-orchestrator/src/client.rs` → `GatewayClient::request()`.

```text
 read 4-byte header          (each read waits up to 2 s, DEFAULT_TIMEOUT)
     │
     ├─ timeout or short read      ──▶ ClientError::Io
     ├─ byte 0 != A5               ──▶ ClientError::Header(BadMagic)
     ├─ PAYLOAD_LEN > 256          ──▶ ClientError::Header(PayloadTooLarge)
     │
 read PAYLOAD_LEN payload bytes    (also for a NACK, so the next reply starts cleanly)
     │
     ├─ command = 80 (ACK)  ──▶ Ok(payload)
     ├─ command = 81 (NACK) ──▶ ClientError::Nack(NackReason::from_payload(payload))
     └─ anything else       ──▶ ClientError::UnexpectedReply
```

A NACK with an empty payload decodes as `NackReason::Unspecified`, which means the
gateway firmware is older than the NACK reasons. A reason byte the host doesn't know
decodes as `NackReason::Other(code)`.

The helper methods on top of `request()`:

| Method | Sends | Returns |
|---|---|---|
| `get_telemetry(id)` | `GetTelemetry` | `Telemetry`, or `MalformedResponse` if the result isn't 8 bytes |
| `ping(id)` | `Ping` | `true` on ACK. `false` on NACK `NodeUnreachable` or `UnknownNode`. An error for any other NACK (the firmware is out of date). |
| `survey(ids)` | `Ping` to each id | The ids that answered. Stops at the first error. |

---

## 10. Every ACK and NACK condition

All the cases in one table, in the order they're checked:

| # | Condition | Checked by | Host gets |
|---|---|---|---|
| 1 | Request payload over 256 bytes | Host, before sending | `ClientError::RequestTooLarge` (nothing sent) |
| 2 | Byte 0 isn't `A5` | Gateway | NACK `05` MalformedFrame |
| 3 | `PAYLOAD_LEN` over 256 | Gateway | NACK `05` MalformedFrame |
| 4 | Command byte not in the table | Gateway | NACK `01` UnknownCommand |
| 5 | Payload empty (no node id) | Gateway | NACK `03` UnknownNode |
| 6 | Node id not in `RX_NODES` | Gateway | NACK `03` UnknownNode |
| 7 | No complete, valid response after 4 attempts (node off, out of range, or every response corrupted) | Gateway | NACK `04` NodeUnreachable |
| 8 | Node response empty, or unknown status byte | Gateway | NACK `07` MalformedResponse |
| 9 | Node status `01`: node doesn't know the command | Node → gateway | NACK `01` UnknownCommand |
| 10 | Node status `02`: node can't do the command | Node → gateway | NACK `02` Unsupported |
| 11 | Node status `00`, result over 256 bytes | Gateway | NACK `06` ResponseTooLarge |
| 12 | Node status `00`, result fits | Gateway | **ACK** with the result |
| 13 | No reply within 2 s (USB unplugged, gateway hung) | Host | `ClientError::Io` (timeout) |

Inside the radio link, problems are fixed by retries and never reach the host directly:

| Problem | Fixed by |
|---|---|
| One radio frame lost | The radio chip retransmits it (up to 15 times) |
| Request lost entirely, or no response yet after 100 ms | The gateway resends the whole request (same `SEQ`) |
| Some response fragments missing | Link NACK; the node resends only those fragments |
| Response CRC wrong | The gateway discards it and resends the whole request |
| Request arrives twice (the response was lost) | The node sends the cached response again without rerunning the command |

They only reach the host as NACK `04` NodeUnreachable, once all retries are used up.

---

## 11. Worked example: `GetTelemetry` from node 1

All bytes below are real. Suppose the node reads 21.5 °C and 40.25 % humidity, and the
gateway's `SEQ` counter is at `07`.

```text
 HOST ──USB──▶ GATEWAY
   [A5, 00 01, 00, 01]
    magic, len 1, GetTelemetry, node 1

 GATEWAY: checks pass; node id 01 is in RX_NODES
   radio request = [00]        destination = 01

 GATEWAY ──radio──▶ NODE 1
   [01, 00, 10, 07, 00,  00, E1 F0]
    dst  src  Req  seq frag  cmd  CRC

 NODE 1: new SEQ 07, so build_response([00])
   response = [00, 41 AC 00 00, 42 21 00 00]
               Ok   21.5 f32     40.25 f32

 NODE 1 ──radio──▶ GATEWAY
   [00, 01, 20, 07, 00,  00, 41 AC 00 00, 42 21 00 00, 0C 17]
    dst  src  Rsp  seq frag  status  temp       humidity    CRC

 GATEWAY: CRC ok, status 00 Ok, remove the status byte
 GATEWAY ──USB──▶ HOST
   [A5, 00 08, 80, 41 AC 00 00, 42 21 00 00]
    magic, len 8, ACK, result

 HOST: Telemetry { temp_c: 21.5, humidity: 40.25 }
```

The same request to a node that's switched off:

```text
 HOST ──▶ GATEWAY   [A5, 00 01, 00, 02]                  node 2
 GATEWAY ──▶ NODE 2 [02, 00, 10, 08, 00, 00, E1 F0]     ×4 attempts, no response
 GATEWAY ──▶ HOST   [A5, 00 01, 81, 04]                  NACK NodeUnreachable
 HOST:              ClientError::Nack(NodeUnreachable)   (ping() returns false)
```

And `GetGpsCord` to a node that has no GPS:

```text
 HOST ──▶ GATEWAY   [A5, 00 01, 03, 01]
 NODE 1 response    [02]                                 Unsupported
 GATEWAY ──▶ HOST   [A5, 00 01, 81, 02]                  NACK Unsupported
```

---

## 12. Limits and timings

| What | Value | Set by |
|---|---|---|
| Host frame payload | 256 bytes max (node id + 255 data bytes, or a 256-byte result) | `MAX_PAYLOAD` |
| Radio frame | 32 bytes: 5 header + 27 data | `NRF24_MTU`, `frame::HEADER_LEN` |
| Fragments per message | 32 | `MAX_FRAGMENTS` |
| Largest radio message | 862 bytes of payload (32 × 27 − 2 CRC) | `max_message_len` |
| Gateway response buffer | 512 bytes | `RESPONSE_BUF` in `gateway_node.rs` |
| Node request/response buffer | 512 bytes | `MESSAGE_BUF` in `rx_node.rs` |
| Radio data rate, channel | 250 kbps, channel 76 (2476 MHz) | `Nrf24Config::default`, `RF_CHANNEL` |
| Radio auto-retransmit | up to 15 times, about 1.5 ms apart | `Nrf24Config::default` |
| Wait for the first response fragment | 100 ms | `LinkConfig::response_timeout` |
| Wait between response fragments | 30 ms | `LinkConfig::fragment_timeout` |
| Gateway retries | 3 (4 attempts in total) | `LinkConfig::max_retries` |
| Host read timeout | 2 s | `DEFAULT_TIMEOUT` in `client.rs` |
| Node reading age | up to about 1 s | `POLL_TIMEOUT` in `rx_node.rs` |

An unreachable node takes about half a second to report: four attempts at 100 ms each,
plus radio retransmits. `survey()` spends that long on each missing node.

## 13. Changing the protocol

The host can't use the firmware crate (it's `no_std`), so `node-orchestrator` keeps its
own copy of the protocol. When you change any of these, change both sides:

| Firmware (`stm32f4-rs`) | Host (`node-orchestrator`) |
|---|---|
| `Command` in `src/command/mod.rs` | `Command` in `src/protocol.rs` |
| `NackReason` in `src/channel/mod.rs` | `NackReason` in `src/protocol.rs` |
| `MAGIC`, `MAX_PAYLOAD`, ACK/NACK bytes in `src/channel/mod.rs` | Same constants in `src/protocol.rs` |
| `Telemetry` encoding in `src/command/mod.rs` | `Telemetry::from_bytes` in `src/protocol.rs` |
| `RX_NODES` in `src/lib.rs` | `AVAILABLE_NODES` in `src/lib.rs` |
| USB VID/PID/serial in `examples/gateway_node.rs` | `GATEWAY_VID/PID/SERIAL` in `src/client.rs` |

`NodeStatus` (`src/command/mod.rs`) stays inside the firmware: the gateway converts it
before anything reaches the host. Changing it needs the gateway and every node reflashed
together.
