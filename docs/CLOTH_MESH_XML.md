# `<cloth-mesh>` XML element

A top-level `<system>` element that opts a mesh into the vertex-cloth solver. hdtSMP64 ignores
unknown top-level elements, so a file carrying `<cloth-mesh>` still loads there unchanged. A
`<cloth-mesh>` inside `<constraint-group>` is ignored with a warning. Nothing in this plugin
consumes the parsed element yet; it is stored on `SmpRig::clothMeshes`.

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
| `stretch-limit` | float  | 1.0..10        | `1.02`  | Longest an edge may get as a multiple of its rest length |
| `thickness`     | float  | (0, 100]       | `0.5`   | Particle radius in game units                            |
| `wind`          | float  | 0..1000        | `1.0`   | Wind force multiplier                                    |

`shape` is trimmed; two `<cloth-mesh>` elements naming the same shape are malformed. A malformed
or out-of-range value rejects the file as malformed, as does a duplicated attribute name inside one
`<cloth-mesh>` or one `<pin>`. Unknown attributes and unknown child elements are ignored and
recorded in `ParseResult::warnings`, so they never decline the file; the same holds for unknown
attributes and child elements of a `<pin>`.

## Children

- `<pin bone="..."/>` — required at least once; `bone` is trimmed and non-empty. Pins hold the cloth
  to the named bone. A repeated `<pin>` for the same bone is stored once. No other child element is
  recognised.
