Problems encountered: planner

Choosing a representation. My first idea was to turn the grid into linked Node objects, each referencing its eight neighbors. I dropped it because the grid already defines every neighbor through row and column offsets. A small helper, _neighbours, replaced the whole structure and saved memory and setup time.

Indexing. The function takes 1-based coordinates, but Python lists are 0-based. My first validation checked the wrong cell and allowed a row one past the end. I now convert the start once into s_row, s_col, and convert back only when adding to the trajectory.

Infinite loop in the walk back. I started the walk from trajectory[0], which holds 1-based coordinates, as if it were 0-based. The search therefore began on the wrong cell and never reached the goal. Starting from s_row, s_col fixed it, and I added an error for the case where no neighbor has the next lower value.

Start on the goal. I first handled this with a separate early return. It returned 0-based coordinates and skipped filling the value map. Removing it fixed both, because the general code already covers this case.

Invalid starts and unreachable goals. An invalid start can be rejected before doing any work, but reachability is only known after the wave. If the start is still unvisited then, I return an empty trajectory.