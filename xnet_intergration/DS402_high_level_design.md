# DS402 High-Level Design

This guide explains the architecture and key design decisions of the
single-axis CiA 402 drive implementation. For the CANopen communication
layer, general device lifecycle, and JSON schema, see the
[integration README](README.md).

## 1. Scope and status

DS402 is optional: a JSON model that enables `drive_402` adds drive behavior
to a CANopen slave; a model without it remains an ordinary device. The
implemented mode is **Profile Position (PP)**. Each slave has one drive axis;
multiple axes require independent slave and model instances, not multiple
axes in one slave.

The native PDS state machine, PP profile generator, device integration, and
internal/external model paths are implemented and covered by native and
fake-XNET tests. The intended VeriStand signal bridge and production
SYNC-to-PCL timing pipeline are not complete or deployment-validated. The
current implementation is not a hard-real-time or physical safety guarantee.

## 2. DS402 architecture

```mermaid
flowchart LR
    Master["Master: commands and profile"] -->|OD inputs| Device
    Device -->|OD outputs| Master
    subgraph Integration["Device integration"]
        Device["Worker: binding, watchdogs, unit adapter"]
        Core["Drive core: PDS and PP profile"]
        Device -->|Inputs| Core
        Core -->|Status| Device
    end
    Core <-->|Demand / feedback| Internal["Internal model"]
    Device <-->|Demand / feedback| Mailbox["External model mailbox"]
    Mailbox <-->|motor_drive_ interface| External["External model"]
```

The internal and external model paths are alternatives.

| Part | DS402 responsibility |
|---|---|
| [Drive core](../402/drive402.hpp) | Interprets drive inputs, owns PDS state and PP demand, and derives drive status. It has no CAN, OD, or XNET dependency. |
| [Device integration](src/device.cpp) | Reads OD inputs, advances the core, publishes outputs, and manages external feedback, action responses, watchdogs, and shutdown. Access to the core and OD is serialized by the device layer. |
| [Configuration model](src/model.cpp) | Validates and binds the DS402 OD and model configuration during initialization. |
| [Device adapter](src/drive_adapter.cpp) | Converts between device OD units, core counts, and external SI units; maps model faults to device codes. |
| Motor model | Follows demand and supplies actuals, limits, fault conditions, and action results. It does not own PDS state, write Statusword, or generate another PP profile. |

The core's `Inputs`/`Status` boundary separates drive decisions from the
communication stack. The device worker owns core execution; an external model
is host-owned and executes independently. In the intended HIL deployment,
each model runs at a fixed PCL step rather than being stepped by SYNC or the
CANopen worker.

## 3. PDS state and action ownership

The PDS state machine is separate from the library runtime state and CANopen
NMT state. NMT is an input to drive policy: Operational permits normal drive
operation, but does not itself enable the drive; leaving Operational requests
a drive-level stopping reaction.

The normal enabling path is:

```mermaid
stateDiagram-v2
    state "Not Ready" as NR
    state "Switch On Disabled" as SD
    state "Ready to Switch On" as RS
    state "Switched On" as SO
    state "Operation Enabled" as OE
    NR --> SD: Local initialization
    SD --> RS: Shutdown
    RS --> SO: Switch On
    SO --> OE: Enable Operation
```

Local initialization advances the first transition. The master requests the
subsequent transitions through Controlword; the labels denote requests, not
automatic completion. The core derives the corresponding Statusword. Operation
Enabled permits normal PP operation when the other conditions are satisfied;
it does not mean the target is reached. The diagram shows only the normal
enabling path; Quick Stop, Disable Voltage, and Fault Reaction provide
stopping/fault paths outside it.

Local initialization can reach Switch On Disabled before the external model is
ready. The drive does not enable itself when the model becomes ready:
Operation Enabled also requires the master's enable request and a ready model.

For the internal model, requested transitions complete within the core. For an
external model, the core issues a non-blocking action and waits for a matching
response. `BUSY` leaves the action pending, `DONE` can commit the transition,
and `ERROR` triggers fault handling. A safety action can preempt an ordinary
pending action and revoke normal output before the PDS transition completes;
the previous Statusword state can therefore still be visible while the action
is pending. External Quick Stop also requires fresh, valid zero velocity
feedback; a state or action acknowledgement alone does not prove physical
standstill.

## 4. PP command and feedback flow

1. The master provides Controlword, requested mode, target position, and
   profile parameters through the configured OD.
2. The device integration reads these values, model health, and NMT permission
   into the core. The core processes PDS transitions and, when operation is
   permitted, generates position and velocity demand.
3. The selected model follows that demand. The worker accepts valid feedback
   and publishes the resulting drive state and actual values through the OD.

The PP core handles set-point acknowledgement, absolute/relative targets,
immediate or pending targets, and halt. Demand is a generated trajectory;
actual position and velocity are model feedback, not the master's target.
Target reached depends on the drive conditions and accepted feedback, not
merely on receiving a target. Statusword also reflects model limits when valid
feedback reports them.

Ownership is intentional: the master controls target/profile inputs; the
core and device layer own drive status, demand, and accepted actuals. The
external model must not write these drive-owned outputs using OD or batch
APIs.

The principal OD objects make this boundary visible:

| Purpose | Examples |
|---|---|
| Master inputs | `0x6040` Controlword, `0x6060` requested mode, `0x607A` target position, `0x6081/0x6083/0x6084` profile rates. |
| Drive outputs | `0x6041` Statusword, `0x6061` mode display, `0x6064` actual position; optional demand, velocity, and fault outputs depend on the device configuration. |

## 5. Motor model boundary

The **internal model** is an ideal-following alternative for functional
testing. The **external model** is selected explicitly and communicates via
the versioned [motor_drive_ interface](include/motor_drive.h) and a private
per-device mailbox. The host creates and schedules the model; the library
does not create its model thread. External-model failure never silently
selects the internal model.

The following illustrates an exchange; heartbeat and feedback are independently
monitored and need not occur in this exact order.

```mermaid
sequenceDiagram
    participant W as Device worker
    participant B as Private mailbox
    participant M as External model
    W->>B: Publish demand, action and token
    M->>B: Read command
    B-->>M: Demand, action and token
    M->>B: Submit complete feedback and action result
    B-->>M: Submission staged
    M->>B: Heartbeat with model progress
    W->>B: Consume staged feedback
    B-->>W: Feedback snapshot
    Note over W: Validate and process feedback
    W->>B: Publish processed feedback result
    M->>B: Read processed feedback result
    B-->>M: Processing result
```

A successful submit stages feedback; it does not mean the worker accepted it
or completed an action. Epoch and sequence identifiers associate responses
with the current session, command, and action, rejecting stale traffic.
Heartbeat, feedback freshness, model readiness, and action completion are
separate checks: heartbeat alone is not valid motion feedback, and a processed
feedback acknowledgement is not an action `DONE`. Before startup completes,
the external model must provide valid heartbeat and complete feedback within
the configured startup timeout; afterward these and pending actions are
monitored independently. Repeated identical submissions do not make old
feedback fresh.

The external interface uses SI units (rad, rad/s, rad/s²), while the core
uses counts-based quantities and the OD uses configured device units. The
device adapter owns these conversions, including configured resolution,
direction and origin. Unit assumptions and fault-code mappings must be
reviewed for the actual device; an EDS alone does not validate physical
behavior.

## 6. Faults, reset, and shutdown

Model faults, stale/missing feedback, heartbeat loss, and action failures or
timeouts can revoke normal output and initiate Fault Reaction. If the
reaction fails or times out, the core still enters Fault, but reports that
physical stopping was not confirmed; it does not fabricate a `DONE`. Stale
actual values are not proof of stopping or target reached.

Healthy feedback alone does not clear a latched Fault. Recovery requires
satisfied health/reset conditions, a new master Fault Reset edge in Fault,
and, for the external model, the matching action completion. Reset or restart
also establishes a new model exchange epoch to prevent old responses from
being accepted.

During external-model stop or reset, keep the existing model exchange running
until the bounded safety handshake finishes. For a threaded host, stop the
drive first, then join the model thread and close its port before
uninitializing or destroying the backend. A failed or timed-out handshake
must be reported, not interpreted as a physical safety confirmation.

## 7. Configuration and development entry points

When `drive_402` is enabled, initialization validates the required PP
objects, their types and ownership, the initial mode and profile values, and
any configured mappings. Required objects are not synthesized. External mode
additionally requires a device adapter and timeout configuration. See
[DS402 PP configuration](README.md#ds402-pp-configuration) for exact
requirements and [the simulator example](tests/modsim_app/README.md) for a
working external-model host.

| Development task | Start here |
|---|---|
| PDS transitions, PP demand, or Statusword | [drive402.hpp](../402/drive402.hpp), [drive402.cpp](../402/drive402.cpp), [drive-core tests](../402/test_drive402.cpp). |
| OD validation, ownership, or units | [model.cpp](src/model.cpp), [drive_adapter.cpp](src/drive_adapter.cpp), [integration tests](tests/test_integration.cpp). |
| Model exchange, watchdogs, or shutdown | [motor_drive.h](include/motor_drive.h), [device.cpp](src/device.cpp), [model simulator](tests/modsim_app/README.md). |

The deployable model interface currently offers asynchronous exchange, not
scheduled reads with validated PCL and hardware clock mapping. Native timing
tests do not establish deterministic cross-domain timing; the signal bridge,
clock mapping, and full HIL deployment need separate validation.
