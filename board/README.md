# board

Linux-side board files for the BeagleBone AI-64: device-tree overlays now; the keep-psc module and the remoteproc
setup are not here yet.

| Overlay source | sha256 of the source | sha256 of the compiled `.dtbo` |
|---|---|---|
| `k3-j721e-ai64-r5fss1-lockstep.dtso` | `ac66d567206994a1ca81d43f323ccea382a5d93e400253d2b8d162d767f0420b` | `90e28de0bb8c4faf28f60a794062646bed50331e6ae97e343f850e37500e5939` |
| `k3-j721e-ai64-ethfw-noserdes.dtso` | `db6dc06ef5360a4e35d85a1278cf313a78ccc97cf1351aa11be20d7770369611` | `28e0a61fe53b258428d391f22216878792a8724ef931352b8c6ebeb0cfc02d8b` |

- **lockstep** puts MAIN R5FSS1 in lockstep and reserves the peripherals the R5F firmware owns, so that Linux does
  not drive them. Its `ti,keep-psc-on` property needs the patched remoteproc module (keep-psc), which is not here.
- **ethfw-noserdes** is TI's Ethernet-firmware overlay without the fragment that remaps the SerDes lanes and breaks
  USB 3 on this board. It keeps the memory regions that TI's vision-apps overlay needs.

Compile and check (dtc 1.6.1 gives the hashes above; the sources are unchanged copies, so keep them byte-exact):

```
dtc -@ -I dts -O dtb -o k3-j721e-ai64-r5fss1-lockstep.dtbo k3-j721e-ai64-r5fss1-lockstep.dtso
```

The `bench` firmware also uses UART1, I2C2 and some GPIO0 lines. The lockstep overlay does not reserve those; the
separate bench overlay that does is not here yet. Installing an overlay changes a board and needs the owner's go.
