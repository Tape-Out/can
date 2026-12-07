<div align="center">

<h1>can</h1>

<a href="https://github.com/Tape-Out/xrspec"><img alt="spec" src="https://img.shields.io/badge/spec-v0.3-2E3440?style=flat-square"></a>
<img alt="lang" src="https://img.shields.io/badge/lang-BSV+BH-4C6A92?style=flat-square">
<img alt="bus" src="https://img.shields.io/badge/bus-flat-5E81AC?style=flat-square">
<a href="LICENSE-MIT"><img alt="MIT" src="https://img.shields.io/badge/MIT-5E81AC?style=flat-square"></a>
<a href="LICENSE-APACHE"><img alt="Apache-2.0" src="https://img.shields.io/badge/Apache--2.0-6D8CB5?style=flat-square"></a>
<a href="LICENSE-MULAN"><img alt="MulanPSL-2.0" src="https://img.shields.io/badge/MulanPSL--2.0-8FC6D6?style=flat-square"></a>

<sub>Classical CAN 2.0B controller with standard and extended frames, automatic retransmission, fault confinement and optional acceptance filter.</sub>

</div>

<hr>

<h3>Configuration</h3>

<div align="center">
<table>
<tr><th align="center" valign="middle"><small>Knob</small></th><th align="center" valign="middle"><small>Default</small></th><th align="center" valign="middle"><small>Type / Domain</small></th><th align="center" valign="middle"><small>Description</small></th></tr>
<tr><td align="center" valign="middle"><small><code>filter</code></small></td><td align="center" valign="middle"><small><code>True</code></small></td><td align="center" valign="middle"><small><code>bool</code></small></td><td align="center" valign="middle"><small>Feature toggle filter</small></td></tr>
<tr><td align="center" valign="middle"><small><code>fd</code></small></td><td align="center" valign="middle"><small><code>False</code></small></td><td align="center" valign="middle"><small><code>bool</code></small></td><td align="center" valign="middle"><small>CAN-FD support (64-byte DLC mapping, CRC-17/21, and data-phase bit timing)</small></td></tr>
<tr><td align="center" valign="middle"><small><code>fifoDepth</code></small></td><td align="center" valign="middle"><small><code>4</code></small></td><td align="center" valign="middle"><small><code>bool</code></small></td><td align="center" valign="middle"><small>RX frame FIFO depth</small></td></tr>
</table>
</div>

<details>
<summary><sub>Register Map</sub></summary>

<br />

<div align="center">
<table>
<tr><th align="center" valign="middle"><small>Offset</small></th><th align="center" valign="middle"><small>Register</small></th><th align="center" valign="middle"><small>Description</small></th></tr>
<tr><td align="center" valign="middle"><small><code>0x000</code></small></td><td align="center" valign="middle"><small><code>ctrl</code></small></td><td align="center" valign="middle"><small>take part in the bus; interrupt enable</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x004</code></small></td><td align="center" valign="middle"><small><code>btr</code></small></td><td align="center" valign="middle"><small>bit timing, each value minus one</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x008</code></small></td><td align="center" valign="middle"><small><code>status</code></small></td><td align="center" valign="middle"><small>fault confinement state, pending transmission, bus idle and the last error code</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x00C</code></small></td><td align="center" valign="middle"><small><code>errcnt</code></small></td><td align="center" valign="middle"><small>transmit and receive error counts</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x010</code></small></td><td align="center" valign="middle"><small><code>txid</code></small></td><td align="center" valign="middle"><small>identifier of the frame to send; a standard identifier sits in 28:18</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x014</code></small></td><td align="center" valign="middle"><small><code>txdlc</code></small></td><td align="center" valign="middle"><small>data length code of the frame to send</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x018</code></small></td><td align="center" valign="middle"><small><code>txd0</code></small></td><td align="center" valign="middle"><small>data bytes 0 to 3 of the frame to send, byte 0 in 7:0</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x01C</code></small></td><td align="center" valign="middle"><small><code>txd1</code></small></td><td align="center" valign="middle"><small>data bytes 4 to 7 of the frame to send</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x020</code></small></td><td align="center" valign="middle"><small><code>cmd</code></small></td><td align="center" valign="middle"><small>request a transmission, or abort the pending one</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x024</code></small></td><td align="center" valign="middle"><small><code>rxid</code></small></td><td align="center" valign="middle"><small>identifier of the last frame received</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x028</code></small></td><td align="center" valign="middle"><small><code>rxdlc</code></small></td><td align="center" valign="middle"><small>data length code of the last frame received</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x02C</code></small></td><td align="center" valign="middle"><small><code>rxd0</code></small></td><td align="center" valign="middle"><small>data bytes 0 to 3 of the last frame received</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x030</code></small></td><td align="center" valign="middle"><small><code>rxd1</code></small></td><td align="center" valign="middle"><small>data bytes 4 to 7 of the last frame received</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x034</code></small></td><td align="center" valign="middle"><small><code>fid</code></small></td><td align="center" valign="middle"><small>acceptance filter identifier</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x038</code></small></td><td align="center" valign="middle"><small><code>fmask</code></small></td><td align="center" valign="middle"><small>acceptance filter mask, one means compare</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x03C</code></small></td><td align="center" valign="middle"><small><code>events</code></small></td><td align="center" valign="middle"><small>sticky events, write one to clear</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x040</code></small></td><td align="center" valign="middle"><small><code>fdctrl</code></small></td><td align="center" valign="middle"><small>CAN-FD control and error state indicator</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x044</code></small></td><td align="center" valign="middle"><small><code>dbtr</code></small></td><td align="center" valign="middle"><small>CAN-FD data phase bit timing, each value minus one</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x048</code></small></td><td align="center" valign="middle"><small><code>fifo_stat</code></small></td><td align="center" valign="middle"><small>RX/TX frame FIFO occupancy and configured depth</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x04C</code></small></td><td align="center" valign="middle"><small><code>irq_set</code></small></td><td align="center" valign="middle"><small>software interrupt injection (write 1 to set)</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x050</code></small></td><td align="center" valign="middle"><small><code>irq_clr</code></small></td><td align="center" valign="middle"><small>software interrupt clear (write 1 to clear)</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x0F4</code></small></td><td align="center" valign="middle"><small><code>arch_id</code></small></td><td align="center" valign="middle"><small>architecture identifier</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x0F8</code></small></td><td align="center" valign="middle"><small><code>cap</code></small></td><td align="center" valign="middle"><small>hardware capability mask</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x0FC</code></small></td><td align="center" valign="middle"><small><code>version</code></small></td><td align="center" valign="middle"><small>IP revision identifier</small></td></tr>
</table>
</div>

</details>

<hr>

<h3>Usage</h3>

```console
$ ran lint can
$ ran test can
$ ran export can -f rdl
```

<hr>

<h3>License</h3>

Licensed under [MIT](LICENSE-MIT), [Apache-2.0](LICENSE-APACHE), or [MulanPSL-2.0](LICENSE-MULAN).
