# hdtSMP64 (Faster HDT-SMP) plugin API

`PluginAPI.h`, `PluginOwnerAPI.h`, `PluginSystemAPI.h` and `PluginGripAPI.h` are
the public plugin interface of
[DaymareOn/hdtSMP64](https://github.com/DaymareOn/hdtSMP64), copied verbatim.
They are distributed under the accompanying [GPL-3.0 license](LICENSE) and
[exceptions](EXCEPTIONS).

The copy comes from the unmerged `feat/grip-plugin-systems` branch (commit
4f59308, interface version 2.3.0), which builds
on the mesh owner and frame listener interfaces of pull requests #479 and #480.
It adds plugin systems, capsule colliders and the grip service. Replace it with
the header from the released hdtSMP64 version once those changes are merged
upstream.
