# `<cloth-mesh>` XML element

A top-level `<system>` element that opts a mesh into the vertex-cloth solver. hdtSMP64 ignores
unknown top-level elements, so a file carrying `<cloth-mesh>` still loads there unchanged. Nothing
in this plugin consumes the parsed element yet; it is stored on `SmpRig::clothMeshes`.

```xml
<cloth-mesh shape="Banner1_Banner" density="full" bend="0.3" stretch-limit="1.02" thickness="0.5" wind="1.0">
  <pin bone="BP_FSMP_0_0"/>
  <pin bone="BP_FSMP_0_1"/>
</cloth-mesh>
```

## Attributes

| Attribute       | Type   | Range          | Default | Meaning                                                  |
| --------------- | ------ | -------------- | ------- | -------------------------------------------------------- |
| `shape`         | string | non-empty      | —       | Required; mesh whose vertices become cloth particles     |
| `density`       | enum   | `full`, `half` | `full`  | Particle sampling density                                |
| `bend`          | float  | 0..1           | `0.3`   | Bending stiffness                                        |
| `stretch-limit` | float  | >= 1.0         | `1.02`  | Longest an edge may get as a multiple of its rest length |
| `thickness`     | float  | > 0            | `0.5`   | Particle radius in game units                            |
| `wind`          | float  | >= 0           | `1.0`   | Wind force multiplier                                    |

`shape` is trimmed; two `<cloth-mesh>` elements naming the same shape are malformed. A malformed
or out-of-range value rejects the file as malformed. Unknown attributes and unknown child elements
are ignored and recorded in `ParseResult::warnings`, so they never decline the file.

## Children

- `<pin bone="..."/>` — required at least once; `bone` is trimmed and non-empty. Pins hold the cloth
  to the named bone. No other child element is recognised.
