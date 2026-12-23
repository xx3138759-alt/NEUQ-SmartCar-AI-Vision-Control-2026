#include "img_handle.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void map_fill(char map[GRID_ROWS][GRID_COLS], char cell)
{
    for (int row = 0; row < GRID_ROWS; row++) {
        for (int col = 0; col < GRID_COLS; col++) map[row][col] = cell;
    }
}

static void assert_safe_route(const PathResult_t *path,
                              const char map[GRID_ROWS][GRID_COLS],
                              Point_t start,
                              Point_t goal,
                              int expected_steps,
                              int expected_turns)
{
    int turns = 0;
    int previous_dr = 0;
    int previous_dc = 0;

    assert(path != NULL && path->success);
    assert(path->status == PLAN_STATUS_OK);
    assert(path->length == expected_steps + 1);
    assert(points_equal(path->points[0], start));
    assert(points_equal(path->points[path->length - 1], goal));
    assert(map[goal.row][goal.col] == '-');

    for (int i = 1; i < path->length; i++) {
        Point_t from = path->points[i - 1];
        Point_t to = path->points[i];
        int dr = (int)to.row - (int)from.row;
        int dc = (int)to.col - (int)from.col;
        char cell = map[to.row][to.col];
        assert((dr == 0) != (dc == 0));
        assert(dr >= -1 && dr <= 1 && dc >= -1 && dc <= 1);
        assert(cell == '-' || cell == '.' || cell == 'C');
        if (i > 1 && (dr != previous_dr || dc != previous_dc)) turns++;
        previous_dr = dr;
        previous_dc = dc;
    }
    assert(turns == expected_turns);
}

static void test_car_covering_target_and_multicell_route(void)
{
    char map[GRID_ROWS][GRID_COLS];
    Point_t start = {5, 5};
    Point_t goal;
    int steps;
    int turns;
    bool reused;

    map_fill(map, '#');
    map[5][5] = 'C';
    map[5][4] = '.';
    map[5][3] = '-';

    PathResult_t path = plan_nearest_observation_floor(
        map, start, NULL, 0, (Point_t){-1, -1},
        &goal, &steps, &turns, &reused);
    assert(!reused);
    assert_safe_route(&path, map, start, (Point_t){5, 3}, 2, 0);
    assert(steps == 2 && turns == 0);
}

static void test_real_path_distance_beats_manhattan_distance(void)
{
    char map[GRID_ROWS][GRID_COLS];
    Point_t start = {5, 5};
    Point_t goal;
    int steps;
    int turns;
    bool reused;

    map_fill(map, '#');
    map[5][5] = 'C';

    /* Manhattan-near goal (5,7) needs a four-step detour around '$'. */
    map[5][6] = '$';
    map[4][5] = '.';
    map[4][6] = '.';
    map[4][7] = '.';
    map[5][7] = '-';

    /* Farther by Manhattan distance, but actually reachable in three steps. */
    map[6][5] = '.';
    map[7][5] = '.';
    map[8][5] = '-';

    PathResult_t path = plan_nearest_observation_floor(
        map, start, NULL, 0, (Point_t){-1, -1},
        &goal, &steps, &turns, &reused);
    assert(points_equal(goal, (Point_t){8, 5}));
    assert_safe_route(&path, map, start, goal, 3, 0);
}

static void test_equal_distance_prefers_fewer_turns(void)
{
    char map[GRID_ROWS][GRID_COLS];
    Point_t start = {5, 5};
    Point_t goal;
    int steps;
    int turns;
    bool reused;

    map_fill(map, '#');
    map[5][5] = 'C';
    map[5][6] = '.';
    map[5][7] = '.';
    map[5][8] = '-';
    map[6][5] = '.';
    map[7][5] = '.';
    map[7][6] = '-';

    PathResult_t path = plan_nearest_observation_floor(
        map, start, NULL, 0, (Point_t){-1, -1},
        &goal, &steps, &turns, &reused);
    assert(points_equal(goal, (Point_t){5, 8}));
    assert_safe_route(&path, map, start, goal, 3, 0);
}

static void test_history_and_immediate_return_debounce(void)
{
    char map[GRID_ROWS][GRID_COLS];
    Point_t start = {5, 5};
    Point_t near_goal = {5, 4};
    Point_t other_goal = {5, 8};
    Point_t avoid[2] = {{5, 4}, {5, 8}};
    Point_t goal;
    int steps;
    int turns;
    bool reused;

    map_fill(map, '#');
    map[5][5] = 'C';
    map[5][4] = '-';
    map[5][6] = '.';
    map[5][7] = '.';
    map[5][8] = '-';

    /* A tried near point is skipped while a fresh floor remains reachable. */
    PathResult_t fresh = plan_nearest_observation_floor(
        map, start, avoid, 1, near_goal,
        &goal, &steps, &turns, &reused);
    assert(!reused);
    assert(points_equal(goal, other_goal));
    assert_safe_route(&fresh, map, start, other_goal, 3, 0);

    /* Once all floors were tried, reuse is allowed but immediate return is not. */
    PathResult_t fallback = plan_nearest_observation_floor(
        map, start, avoid, 2, near_goal,
        &goal, &steps, &turns, &reused);
    assert(reused);
    assert(points_equal(goal, other_goal));
    assert_safe_route(&fallback, map, start, other_goal, 3, 0);
}

static void test_no_reachable_floor(void)
{
    char map[GRID_ROWS][GRID_COLS];
    Point_t goal = {0, 0};
    int steps = -1;
    int turns = -1;
    bool reused = true;

    map_fill(map, '#');
    map[5][5] = 'C';
    map[5][6] = '.';
    map[5][7] = '$';
    map[4][5] = '*';
    map[6][5] = 't';

    PathResult_t path = plan_nearest_observation_floor(
        map, (Point_t){5, 5}, NULL, 0, (Point_t){-1, -1},
        &goal, &steps, &turns, &reused);
    assert(!path.success);
    assert(path.status == PLAN_STATUS_NO_PATH);
    assert(goal.row == -1 && goal.col == -1);
    assert(steps == 0 && turns == 0 && !reused);
}

int main(void)
{
    test_car_covering_target_and_multicell_route();
    test_real_path_distance_beats_manhattan_distance();
    test_equal_distance_prefers_fewer_turns();
    test_history_and_immediate_return_debounce();
    test_no_reachable_floor();
    puts("observe relocate planner tests passed");
    return 0;
}
