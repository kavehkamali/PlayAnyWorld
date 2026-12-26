# Grip, drop or lay out a towel
When: Moving a towel to a table, dropping it on the floor or laying it out for folding.

- Aim grab_cloth at a raised fold with plenty of fabric rather than a thin edge that can slip free.
- If the edge slips, retry grab_cloth directly with the same hand on a fuller fold instead of taking a separate head camera look.
- If place reports an empty hand after grab_cloth, repeat grab_cloth with the same hand and retry place.
- For a simple floor drop, use move_hand to hold the towel above clear floor and open the fingers with set_fingers instead of trying to reach the floor with place.
- For folding, aim lay_cloth near a table edge with clear standing space so both hands can reach, and set keep_hold to true for fold_over.
<!-- updated by Astra on 2026-12-25 -->
