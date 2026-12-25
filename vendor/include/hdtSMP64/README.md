# hdtSMP64 (Faster HDT-SMP) plugin API

`PluginAPI.h`, `PluginOwnerAPI.h`, `PluginSystemAPI.h`, `PluginGripAPI.h` and
`PluginTypes.h` are the public plugin interface of
[DaymareOn/hdtSMP64](https://github.com/DaymareOn/hdtSMP64), copied verbatim.
They are distributed under the accompanying [GPL-3.0 license](LICENSE) and
[exceptions](EXCEPTIONS).

The copy comes from the unmerged `feat/api-cloth-tearing` branch (commit
a1b959f, interface version 2.3.0), the last of four that build on the mesh
owner and frame listener interfaces of pull requests #479 and #480. They add the
grip service, plugin systems, capsule colliders and cloth tearing. Replace it
with the headers from the released hdtSMP64 version once those changes are merged
upstream.
