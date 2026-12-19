Solves a coin change problem (the fewest coins of 2, 7, 8 and 19 units that add up to a given amount) with the generic A* search algorithm in mrpt::graphs::CAStarAlgorithm.

Each partial solution is a number of coins of each value. The example derives
from CAStarAlgorithm and implements its five virtual methods:
isSolutionEnded(), isSolutionValid(), generateChildren() (add one more coin of
each value), getCost() (the number of coins so far) and getHeuristic() (the
remaining amount divided by 19, a lower bound of the coins still needed, so
the solution found is optimal). The search time is limited to 15 seconds,
after which the best solution found so far, if any, is reported as possibly
not optimal.

Example console output:

```
Input an integer number to solve a problem, or "e" to end.
761
An optimal solution has been found:
	2 coins of 2 piastres.
	0 coins of 7 piastres.
	2 coins of 8 piastres.
	39 coins of 19 piastres.
```
