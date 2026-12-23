#include <assert.h>
#include <string.h>

/* Include the implementation so this host-only regression test can exercise
 * the private joint-recognition bookkeeping without exposing test APIs in the
 * embedded production header. */
#include "../code/Logic_Stage2.c"

volatile uint32_t g_sys_ms;
uint8_t g_nav_mode_enabled;

void WirelessUart_WriteString(const char *s)
{
    (void)s;
}

static Stage2_Item_t item(int row, int col, int number,
                          uint8_t visited, uint8_t kind)
{
    Stage2_Item_t result;
    memset(&result, 0, sizeof(result));
    result.row = row;
    result.col = col;
    result.number = number;
    result.visited = visited;
    result.kind = kind;
    return result;
}

static void reset_fixture(void)
{
    memset(s_scan_items, 0, sizeof(s_scan_items));
    memset(s_box_results, 0, sizeof(s_box_results));
    memset(s_dest_results, 0, sizeof(s_dest_results));
    memset(g_pairs, 0, sizeof(g_pairs));
    memset(s_pair_inferred, 0, sizeof(s_pair_inferred));
    memset(s_pair_uncertain, 0, sizeof(s_pair_uncertain));
    memset(s_pair_deferred_signature, 0, sizeof(s_pair_deferred_signature));
    s_scan_count = 0;
    s_box_result_count = 0;
    s_dest_result_count = 0;
    g_pair_count = 0;
    s_joint_recognition_scan = 1U;
    s_active_preload_valid = 0U;
    s_game_mode = GAME_MODE_STAGE2;
    s_hidden_trigger_active = 0U;
    Stage2_ResetVisionVote();
}

static void add_known_preload(int row, int col, int number)
{
    s_box_results[s_box_result_count++] =
        item(row, col, number, 1U, PHASE_BOX);
}

static Box_Dest_Pair_t *find_pair_by_box(int row, int col)
{
    for (int i = 0; i < g_pair_count; i++) {
        if (g_pairs[i].box_row == row && g_pairs[i].box_col == col) {
            return &g_pairs[i];
        }
    }
    return NULL;
}

static void transfer_and_build_pairs(void)
{
    for (int i = 0; i < s_scan_count; i++) {
        if (s_scan_items[i].kind == PHASE_BOX) {
            Stage2_AddBoxResult(s_scan_items[i]);
        } else {
            Stage2_AddDestResult(s_scan_items[i]);
        }
    }
    Stage2_BuildPairs();
}

static void test_known_box_infers_last_destination(void)
{
    Box_Dest_Pair_t *pair;
    reset_fixture();
    add_known_preload(1, 1, 11);
    s_scan_items[0] = item(2, 2, 12, 1U, PHASE_BOX);
    s_scan_items[1] = item(3, 3, 1, 1U, PHASE_DEST);
    s_scan_items[2] = item(4, 4, -1, 0U, PHASE_DEST);
    s_scan_count = 3;

    assert(Stage2_TryJointRecognitionElimination() == 1U);
    assert(s_scan_items[2].visited == 1U);
    assert(s_scan_items[2].inferred == 1U);
    assert(s_scan_items[2].number == 2);

    transfer_and_build_pairs();
    assert(g_pair_count == 2);
    pair = find_pair_by_box(2, 2);
    assert(pair != NULL);
    assert(pair->dest_row == 4 && pair->dest_col == 4);
    assert(pair->source == STAGE2_PAIR_BY_ELIMINATION);
}

static void test_known_destination_infers_last_box(void)
{
    Box_Dest_Pair_t *pair;
    reset_fixture();
    add_known_preload(1, 1, 11);
    s_scan_items[0] = item(2, 2, -1, 0U, PHASE_BOX);
    s_scan_items[1] = item(3, 3, 1, 1U, PHASE_DEST);
    s_scan_items[2] = item(4, 4, 2, 1U, PHASE_DEST);
    s_scan_count = 3;

    assert(Stage2_TryJointRecognitionElimination() == 1U);
    assert(s_scan_items[0].visited == 1U);
    assert(s_scan_items[0].inferred == 1U);
    assert(s_scan_items[0].number == 12);

    transfer_and_build_pairs();
    assert(g_pair_count == 2);
    pair = find_pair_by_box(2, 2);
    assert(pair != NULL);
    assert(pair->dest_row == 4 && pair->dest_col == 4);
    assert(pair->source == STAGE2_PAIR_BY_ELIMINATION);
}

static void test_both_last_objects_can_skip_number_recognition(void)
{
    Box_Dest_Pair_t *pair;
    reset_fixture();
    add_known_preload(1, 1, 11);
    s_scan_items[0] = item(2, 2, -1, 0U, PHASE_BOX);
    s_scan_items[1] = item(3, 3, 1, 1U, PHASE_DEST);
    s_scan_items[2] = item(4, 4, -1, 0U, PHASE_DEST);
    s_scan_count = 3;

    assert(Stage2_TryJointRecognitionElimination() == 1U);
    assert(s_scan_items[0].visited == 1U && s_scan_items[0].inferred == 1U);
    assert(s_scan_items[2].visited == 1U && s_scan_items[2].inferred == 1U);
    assert(s_scan_items[0].number == -1);
    assert(s_scan_items[2].number == -1);

    transfer_and_build_pairs();
    assert(g_pair_count == 2);
    pair = find_pair_by_box(2, 2);
    assert(pair != NULL);
    assert(pair->dest_row == 4 && pair->dest_col == 4);
    assert(pair->number == -1 && pair->dest_number == -1);
    assert(pair->source == STAGE2_PAIR_BY_ELIMINATION);
}

static void test_duplicate_number_disables_elimination(void)
{
    reset_fixture();
    add_known_preload(1, 1, 11);
    s_scan_items[0] = item(2, 2, 11, 1U, PHASE_BOX);
    s_scan_items[1] = item(3, 3, -1, 0U, PHASE_BOX);
    s_scan_items[2] = item(4, 4, 1, 1U, PHASE_DEST);
    s_scan_items[3] = item(5, 5, 2, 1U, PHASE_DEST);
    s_scan_items[4] = item(6, 6, -1, 0U, PHASE_DEST);
    s_scan_count = 5;

    assert(Stage2_TryJointRecognitionElimination() == 0U);
    assert(s_scan_items[1].visited == 0U);
    assert(s_scan_items[4].visited == 0U);
}

static void test_two_plus_one_vision_vote(void)
{
    int winner = -1;

    Stage2_ResetVisionVote();
    assert(Stage2_AddVisionVote(12, &winner) == STAGE2_VISION_VOTE_PENDING);
    assert(Stage2_AddVisionVote(12, &winner) == STAGE2_VISION_VOTE_LOCKED);
    assert(winner == 12);
    assert(s_vision_sample_count == 2U);

    Stage2_ResetVisionVote();
    assert(Stage2_AddVisionVote(12, &winner) == STAGE2_VISION_VOTE_PENDING);
    assert(Stage2_AddVisionVote(13, &winner) == STAGE2_VISION_VOTE_PENDING);
    assert(Stage2_AddVisionVote(12, &winner) == STAGE2_VISION_VOTE_LOCKED);
    assert(winner == 12);

    Stage2_ResetVisionVote();
    assert(Stage2_AddVisionVote(12, &winner) == STAGE2_VISION_VOTE_PENDING);
    assert(Stage2_AddVisionVote(13, &winner) == STAGE2_VISION_VOTE_PENDING);
    assert(Stage2_AddVisionVote(14, &winner) == STAGE2_VISION_VOTE_CONFLICT);
    assert(winner == -1);
}

static void test_confirmed_pair_precedes_fallback_and_inferred_pair(void)
{
    char map[MAP_ROWS][MAP_COLS];
    int unfinished = 0;
    int confidence = -1;

    reset_fixture();
    memset(map, '-', sizeof(map));
    g_pair_count = 2;
    g_pairs[0].box_row = 1;
    g_pairs[0].box_col = 1;
    g_pairs[0].dest_row = 2;
    g_pairs[0].dest_col = 2;
    g_pairs[0].source = STAGE2_PAIR_BY_ELIMINATION;
    g_pairs[1].box_row = 8;
    g_pairs[1].box_col = 8;
    g_pairs[1].dest_row = 9;
    g_pairs[1].dest_col = 9;
    g_pairs[1].source = STAGE2_PAIR_BY_NUMBER;
    map[1][1] = '$';
    map[8][8] = '$';

    /* 即使数量异常已形成隐藏箱疑点，也不能屏蔽可见的编号明确配对。 */
    s_hidden_trigger_active = 1U;
    assert(Stage2_SelectReadyPair(map, 0, 0, 0x1234U,
                                  &unfinished, &confidence) == 1);
    assert(unfinished == 2);
    assert(confidence == 0);

    g_pairs[1].is_completed = 1U;
    assert(Stage2_SelectReadyPair(map, 0, 0, 0x1234U,
                                  &unfinished, &confidence) == 0);
    assert(unfinished == 1);
    assert(confidence == 1);
}

int main(void)
{
    test_known_box_infers_last_destination();
    test_known_destination_infers_last_box();
    test_both_last_objects_can_skip_number_recognition();
    test_duplicate_number_disables_elimination();
    test_two_plus_one_vision_vote();
    test_confirmed_pair_precedes_fallback_and_inferred_pair();
    return 0;
}
