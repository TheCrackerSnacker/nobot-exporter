## What is exported

## Configurations

If two parts with different configurations have different materials or colors, both materials or colors are exported. However, if the part shares the same material and color as another part, their configuration entries will be merged. Because of this, if the material or configuration is absent for a part configuration pair, it is best to look for the material and color of a different configuration of the same part. Onshape ensures that no ambiguous cases arise, so it is safe to use the color and version of ANY part with the same elementid and version.

This occurs regardless of if the either part is hidden. Supressing a part removes it from the metadata response.

Parts with identical color and material will always be exported as different metadata entries if their version id differs.

## Standard content

Standard content metadata does not include color information. Instead, it should be assumed to be a medium gray (#898989).


