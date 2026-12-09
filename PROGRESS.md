
## 2026-12-09 image 17 (collection pack + loopmem d32c1e98): STOPPED on hardware
- Pack: 12 full-rig factory patches, emu10 rig worst 33-93 % of the 59.9k-slot limit, nulls -101..-121 dB. Image 17 sha256 1dcc11bd720a8fb69f8ec4a5d0cc771416a6e2228d0d322f6736a0f930407201, gp50_flash check ok, simulator loads all 12 patches.
- Pedal: flash PASS, but patch loads break: patch 0 gets Amp/Delay/Hall only (Power + Cab missing, a garbled BEGIN passed crc8), every later load hangs with the control resending. Silent output. See hw-log 09:55-10:10.
- Open: tell pack vs looper merge apart (image 16 = looper agent's build loaded patches 0 and 8 fine).
- Fixed (images 19-23): stale saved patches from the old pack (now tied to a pack id), held-DSP test signal overflowing the UART FIFO on bulk frames (paused while held), unbounded resend (3 tries then 500 ms quiet), PARA direction. Image 22 on the pedal: all 12 factory rigs load and play, DSP peak 52-90 %, 0 late. Image 23 (+ PARA fix, rig-first UI) left on the pedal: sha256 689c09325128e5a54308e370410c182fee54092b65b970af578315b167fe10a2.
