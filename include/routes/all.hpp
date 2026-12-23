#pragma once

// Every planned run. MADE BY docs/planner/make_code.py from docs/planner/runs.txt.
#include "A1.hpp"
#include "A2.hpp"
#include "L1.hpp"
#include "B1.hpp"
#include "L2.hpp"
#include "B2.hpp"
#include "L3.hpp"
#include "B3.hpp"
#include "L4.hpp"
#include "B4.hpp"
#include "L5.hpp"
#include "B5.hpp"
#include "L6.hpp"
#include "B6.hpp"
#include "A5.hpp"
#include "183.hpp"
#include "188.hpp"

#define FOR_EACH_RUN(X) \
	X(A1, "A1: AWP alone") \
	X(A2, "A2: Most points") \
	X(L1, "L1: Preload") \
	X(B1, "B1: Preload") \
	X(L2, "L2: 4 on alliance") \
	X(B2, "B2: 4 on alliance") \
	X(L3, "L3: Line stacks") \
	X(B3, "B3: Line stacks") \
	X(L4, "L4: Walls + lines") \
	X(B4, "B4: Walls + lines") \
	X(L5, "L5: Red-blue + lines") \
	X(B5, "B5: Red-blue + lines") \
	X(L6, "L6: Red-blue + wall") \
	X(B6, "B6: Red-blue + wall") \
	X(A5, "A5: Short safe") \
	X(183, "S183: Skills 183 safe") \
	X(188, "S188: Skills 188")
