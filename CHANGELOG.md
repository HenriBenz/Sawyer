# Changelog

## Unreleased

- **Pocket**: clears closed outlines with rings from the inside out, ramped entry along the innermost ring, stock
  to leave on walls and floor with finishing passes (own feed and direction); checks that no material is left inside.
- **Profile** wall angle: the tool tilts across the path for sloped walls, positive for an undercut (wider at the
  bottom), negative for draft.
- **Bore**: holes more than twice the cutter's diameter are roughed in several helices from the centre outwards
  (new input Step over, default 0.4).
- **Join Toolpaths** accepts toolpaths made with the same cutter at different feeds (roughing and finishing).
- **Profile**: an open curve with Side outside or inside is cut on the curve, with a remark, instead of an error.
- Error messages on the canvas no longer end in "(Parameter 'x')".
- README: Food4Rhino badge links to the Sawyer page; the missing example file is no longer referenced.

## 0.1.0-beta.1 (2026-12-06)

First public pre-release.

- **Create Mill Tool**: cutter shape, size, stick-out, feeds, flutes; feed from spindle speed and chip load.
- **Profile**, **Drill**, **Bore** (helical hole milling with an optional finishing helix: own allowance, feed,
  pitch and direction), **Import Planes** for toolpaths from other tools.
- **Spindle Tool**: Robots tool from a calibrated collet plane, the spindle's slide in its holder and the stick-out.
- **Tool Roll**: picks the rotation about the tool axis for every move (reach, joint limits, wrist,
  configuration, joint windows for cables) and reports joint usage.
- **To Robots**: feeds become robot speeds; rapids, blend zones, an optional home pose and a park position above the
  first and last move (default 100 mm), so the program starts and ends with the tool held as it cuts.
- **Join Toolpaths**, **Deconstruct Toolpath**.
- Validated on a KUKA KR10 R1100 sixx (KR C4 compact) with a Makita trim router: 20 mm bench-dog holes in a workbench top.
