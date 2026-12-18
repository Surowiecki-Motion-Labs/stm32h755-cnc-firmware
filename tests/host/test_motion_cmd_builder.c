#include "test_util.h"
#include "motion_cmd_builder.h"
#include "machine_state.h"
#include "gcode_parser.h"

static cmd_build_result_t build_from_line(const char *line,
                                          m_state_t *state,
                                          ipc_command_t *cmd,
                                          cmd_build_error_t *err)
{
    g_cmd_t parsed;

    CHECK_EQ(parse_line(line, &parsed), PARSE_OK);

    return motion_cmd_build(&parsed, state, cmd, err);
}

static void absolute_move_converts_units(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    CHECK_EQ(build_from_line("G1 X10000 Y5000 Z250 F1000;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(err, CMD_B_ERR_NONE);
    CHECK_EQ(cmd.type, IPC_CMD_START_SEGMENT);
    CHECK_EQ(cmd.segment.target_steps[AXIS_X], 12800);
    CHECK_EQ(cmd.segment.target_steps[AXIS_Y], 6400);
    CHECK_EQ(cmd.segment.target_steps[AXIS_Z], 320);
    CHECK_EQ(cmd.segment.feed, 21333);

    CHECK_EQ(state.x_um, 10000);
    CHECK_EQ(state.y_um, 5000);
    CHECK_EQ(state.z_um, 250);
    CHECK_EQ(state.feed, 1000);
    CHECK_EQ(state.feed_valid, 1);
}

static void rapid_uses_fixed_feed(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    CHECK_EQ(build_from_line("G0 X1000;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.segment.target_steps[AXIS_X], 1280);
    CHECK_EQ(cmd.segment.feed, 42667);
}

static void modal_feed_is_remembered(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    CHECK_EQ(build_from_line("G1 X1000 F500;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.segment.feed, 10667);

    CHECK_EQ(build_from_line("G1 X2000;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.segment.target_steps[AXIS_X], 2560);
    CHECK_EQ(cmd.segment.feed, 10667);
}

static void incremental_mode_adds_to_current_position(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    CHECK_EQ(build_from_line("G1 X10000 F1000;", &state, &cmd, &err), CMD_WITH_IPC);

    CHECK_EQ(build_from_line("G91;", &state, &cmd, &err), CMD_NO_IPC);
    CHECK_EQ(state.pos_mode, M_POS_INCR);

    CHECK_EQ(build_from_line("G1 X1000 Y-500;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.segment.target_steps[AXIS_X], 14080);
    CHECK_EQ(cmd.segment.target_steps[AXIS_Y], -640);
    CHECK_EQ(state.x_um, 11000);
    CHECK_EQ(state.y_um, -500);

    CHECK_EQ(build_from_line("G90;", &state, &cmd, &err), CMD_NO_IPC);
    CHECK_EQ(state.pos_mode, M_POS_ABS);

    CHECK_EQ(build_from_line("G1 X1000;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.segment.target_steps[AXIS_X], 1280);
    CHECK_EQ(cmd.segment.target_steps[AXIS_Y], -640);
}

static void negative_targets_round_away_from_zero(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    CHECK_EQ(build_from_line("G1 X-10000 F1000;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.segment.target_steps[AXIS_X], -12800);
    CHECK_EQ(state.x_um, -10000);

    CHECK_EQ(build_from_line("G91;", &state, &cmd, &err), CMD_NO_IPC);
    CHECK_EQ(build_from_line("G1 X-1;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(state.x_um, -10001);
    CHECK_EQ(cmd.segment.target_steps[AXIS_X], -12801);
}

static void missing_feed_is_an_error(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    CHECK_EQ(build_from_line("G1 X1000;", &state, &cmd, &err), CMD_BUILD_ERR);
    CHECK_EQ(err, CMD_B_ERR_NO_FEED);
    CHECK_EQ(state.x_um, 0);
}

static void zero_length_move_does_not_emit_ipc(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    CHECK_EQ(build_from_line("G1 X0 F100;", &state, &cmd, &err), CMD_NO_IPC);
    CHECK_EQ(err, CMD_B_ERR_NONE);
    CHECK_EQ(state.feed, 100);
    CHECK_EQ(state.feed_valid, 1);
}

static void spindle_commands_build_ipc(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);

    CHECK_EQ(build_from_line("M3 S6000;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.type, IPC_CMD_SPINDLE_SET);
    CHECK_EQ(cmd.spindle.rpm, 6000);
    CHECK_EQ(cmd.spindle.direction_cw, 1);
    CHECK_EQ(state.spindle_on, 1);
    CHECK_EQ(state.spindle_rpm, 6000);

    CHECK_EQ(build_from_line("M4 S8000;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.spindle.rpm, 8000);
    CHECK_EQ(cmd.spindle.direction_cw, 0);
    CHECK_EQ(state.spindle_dir, M_SP_DIR_CCW);

    /* M3 without S reuses modal RPM */
    CHECK_EQ(build_from_line("M3;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.spindle.rpm, 8000);
    CHECK_EQ(cmd.spindle.direction_cw, 1);

    /* speed-only while spindle is on => immediate SPINDLE_SET */
    CHECK_EQ(build_from_line("S4000;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.type, IPC_CMD_SPINDLE_SET);
    CHECK_EQ(cmd.spindle.rpm, 4000);
    CHECK_EQ(cmd.spindle.direction_cw, 1);

    CHECK_EQ(build_from_line("M5;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.type, IPC_CMD_SPINDLE_STOP);
    CHECK_EQ(state.spindle_on, 0);
}

static void spindle_speed_without_spindle_stays_modal(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);

    CHECK_EQ(build_from_line("S4000;", &state, &cmd, &err), CMD_NO_IPC);
    CHECK_EQ(state.spindle_rpm, 4000);
    CHECK_EQ(state.spindle_rpm_valid, 1);

    CHECK_EQ(build_from_line("M3;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.type, IPC_CMD_SPINDLE_SET);
    CHECK_EQ(cmd.spindle.rpm, 4000);
    CHECK_EQ(cmd.spindle.direction_cw, 1);
}

static void spindle_start_without_rpm_is_an_error(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    CHECK_EQ(build_from_line("M3;", &state, &cmd, &err), CMD_BUILD_ERR);
    CHECK_EQ(err, CMD_B_ERR_NO_SP);
    CHECK_EQ(state.spindle_on, 0);
}

static void homing_command_carries_axis_selection(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);

    CHECK_EQ(build_from_line("G28;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.type, IPC_CMD_HOME);
    CHECK_EQ(cmd.home.home_x, 0);
    CHECK_EQ(cmd.home.home_y, 0);
    CHECK_EQ(cmd.home.home_z, 0);

    CHECK_EQ(build_from_line("G28 Y Z;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.type, IPC_CMD_HOME);
    CHECK_EQ(cmd.home.home_x, 0);
    CHECK_EQ(cmd.home.home_y, 1);
    CHECK_EQ(cmd.home.home_z, 1);
}

static void homing_resets_modal_position_for_subsequent_moves(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    CHECK_EQ(build_from_line("G1 X10000 Y2000 Z300 F1000;", &state, &cmd, &err),
             CMD_WITH_IPC);
    CHECK_EQ(state.x_um, 10000);
    CHECK_EQ(state.y_um, 2000);
    CHECK_EQ(state.z_um, 300);

    /* G28 homes all axes to their home offsets (0) */
    CHECK_EQ(build_from_line("G28;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.type, IPC_CMD_HOME);
    CHECK_EQ(state.x_um, 0);
    CHECK_EQ(state.y_um, 0);
    CHECK_EQ(state.z_um, 0);

    /* incremental move after homing is relative to the homed coordinate 0 */
    CHECK_EQ(build_from_line("G91;", &state, &cmd, &err), CMD_NO_IPC);
    CHECK_EQ(build_from_line("G1 X500 F6000;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.segment.target_steps[AXIS_X], 640);
    CHECK_EQ(state.x_um, 500);

    /* selected-axis G28 only resets the homed axis */
    m_state_init(&state);
    CHECK_EQ(build_from_line("G1 X10000 Y2000 Z300 F1000;", &state, &cmd, &err),
             CMD_WITH_IPC);
    CHECK_EQ(build_from_line("G28 Y;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.type, IPC_CMD_HOME);
    CHECK_EQ(cmd.home.home_y, 1);
    CHECK_EQ(state.x_um, 10000);
    CHECK_EQ(state.y_um, 0);
    CHECK_EQ(state.z_um, 300);
    CHECK_EQ(build_from_line("G91;", &state, &cmd, &err), CMD_NO_IPC);
    CHECK_EQ(build_from_line("G1 Y100;", &state, &cmd, &err), CMD_WITH_IPC);
    CHECK_EQ(cmd.segment.target_steps[AXIS_Y], 128);
    CHECK_EQ(state.x_um, 10000);
    CHECK_EQ(state.y_um, 100);
    CHECK_EQ(state.z_um, 300);
}

static void null_arguments_are_reported(void)
{
    m_state_t state;
    ipc_command_t cmd;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    CHECK_EQ(motion_cmd_build(0, &state, &cmd, &err), CMD_BUILD_ERR);
    CHECK_EQ(err, CMD_B_ERR_NULL);

    err = CMD_B_ERR_NONE;
    g_cmd_t parsed = g_cmd_t_default();
    CHECK_EQ(motion_cmd_build(&parsed, &state, &cmd, &err), CMD_BUILD_ERR);
    CHECK_EQ(err, CMD_B_ERR_UNSUPP);
}

static cmd_build_result_t build_arc_from_line(const char *line,
                                              m_state_t *state,
                                              gcode_arc_plan_t *plan,
                                              cmd_build_error_t *err)
{
    g_cmd_t parsed;

    CHECK_EQ(parse_line(line, &parsed), PARSE_OK);

    return motion_cmd_build_arc(&parsed, state, plan, err);
}

static void arc_quarter_circle_plan_geometry_and_feed(void)
{
    m_state_t state;
    gcode_arc_plan_t plan;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    m_state_set_pos(&state, 1000, 0, 0); /* start (1000, 0) um */

    /* center (0,0), CCW quarter to (0,1000), F6000 -> 128000 steps/s */
    CHECK_EQ(build_arc_from_line("G3 X0 Y1000 I-1000 J0 F6000;", &state, &plan, &err),
             CMD_WITH_IPC);
    CHECK_EQ(err, CMD_B_ERR_NONE);
    CHECK(plan.count >= 15U && plan.count <= 25U);

    CHECK(plan.segments[0].target_steps[AXIS_X] < 1280);
    CHECK(plan.segments[0].target_steps[AXIS_X] > 0);
    CHECK(plan.segments[0].target_steps[AXIS_Y] > 0);
    CHECK(plan.segments[0].feed > 90000U && plan.segments[0].feed <= 128000U);

    const m_segment_t *last = &plan.segments[plan.count - 1U];
    CHECK_EQ(last->target_steps[AXIS_X], 0);
    CHECK_EQ(last->target_steps[AXIS_Y], 1280);
    CHECK_EQ(last->target_steps[AXIS_Z], 0);

    /* every chord keeps tangential speed ~F6000 (major/chord scaling) */
    for (uint16_t i = 0; i < plan.count; i++)
    {
        CHECK(plan.segments[i].feed >= 90000U);
        CHECK(plan.segments[i].feed <= 128000U);
    }

    CHECK_EQ(state.x_um, 0);
    CHECK_EQ(state.y_um, 1000);
    CHECK_EQ(state.feed, 6000);
    CHECK_EQ(state.feed_valid, 1);
}

static void arc_cw_half_circle_and_full_circle(void)
{
    m_state_t state;
    gcode_arc_plan_t plan;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    /* CW half circle from (1000,0) via negative Y to (-1000,0) */
    m_state_init(&state);
    m_state_set_pos(&state, 1000, 0, 0);
    CHECK_EQ(build_arc_from_line("G2 X-1000 Y0 I-1000 J0 F600;", &state, &plan, &err),
             CMD_WITH_IPC);
    CHECK(plan.count >= 30U && plan.count <= 50U);
    CHECK(plan.segments[0].target_steps[AXIS_Y] < 0);
    CHECK_EQ(plan.segments[plan.count - 1U].target_steps[AXIS_X], -1280);
    CHECK_EQ(plan.segments[plan.count - 1U].target_steps[AXIS_Y], 0);
    CHECK_EQ(state.x_um, -1000);
    CHECK_EQ(state.y_um, 0);

    /* full circle: endpoint equals start, starts and ends at (1000,0) */
    m_state_init(&state);
    m_state_set_pos(&state, 1000, 0, 0);
    CHECK_EQ(build_arc_from_line("G2 X1000 Y0 I-1000 J0 F6000;", &state, &plan, &err),
             CMD_WITH_IPC);
    CHECK(plan.count >= 60U && plan.count <= 100U);
    CHECK_EQ(plan.segments[plan.count - 1U].target_steps[AXIS_X], 1280);
    CHECK_EQ(plan.segments[plan.count - 1U].target_steps[AXIS_Y], 0);
    CHECK(plan.segments[0].target_steps[AXIS_X] != 1280 ||
          plan.segments[0].target_steps[AXIS_Y] != 0);
    CHECK_EQ(state.x_um, 1000);
    CHECK_EQ(state.y_um, 0);
}

static void arc_incremental_mode_and_errors(void)
{
    m_state_t state;
    ipc_command_t cmd;
    gcode_arc_plan_t plan;
    cmd_build_error_t err = CMD_B_ERR_NONE;

    m_state_init(&state);
    m_state_set_pos(&state, 1000, 0, 0);
    CHECK_EQ(build_from_line("G91;", &state, &cmd, &err), CMD_NO_IPC);
    CHECK_EQ(build_arc_from_line("G3 X-1000 Y1000 I-1000 J0 F6000;", &state, &plan, &err),
             CMD_WITH_IPC);
    CHECK_EQ(plan.segments[plan.count - 1U].target_steps[AXIS_X], 0);
    CHECK_EQ(plan.segments[plan.count - 1U].target_steps[AXIS_Y], 1280);
    CHECK_EQ(state.x_um, 0);
    CHECK_EQ(state.y_um, 1000);

    /* radius mismatch rejected without moving modal state */
    m_state_init(&state);
    CHECK_EQ(build_arc_from_line("G2 X1000 Y500 I500 J0 F600;", &state, &plan, &err),
             CMD_BUILD_ERR);
    CHECK_EQ(state.x_um, 0);
    CHECK_EQ(state.y_um, 0);

    /* missing feed rejected (no modal feed yet) */
    m_state_init(&state);
    CHECK_EQ(build_arc_from_line("G2 X1000 Y0 I500 J0;", &state, &plan, &err),
             CMD_BUILD_ERR);
    CHECK_EQ(err, CMD_B_ERR_NO_FEED);

    /* null arguments */
    m_state_init(&state);
    CHECK_EQ(motion_cmd_build_arc(0, &state, &plan, &err), CMD_BUILD_ERR);
    CHECK_EQ(err, CMD_B_ERR_NULL);
    g_cmd_t parsed = g_cmd_t_default();
    CHECK_EQ(motion_cmd_build_arc(&parsed, &state, &plan, &err), CMD_BUILD_ERR);
}

int main(void)
{
    RUN_TEST(absolute_move_converts_units);
    RUN_TEST(rapid_uses_fixed_feed);
    RUN_TEST(modal_feed_is_remembered);
    RUN_TEST(incremental_mode_adds_to_current_position);
    RUN_TEST(negative_targets_round_away_from_zero);
    RUN_TEST(missing_feed_is_an_error);
    RUN_TEST(zero_length_move_does_not_emit_ipc);
    RUN_TEST(spindle_commands_build_ipc);
    RUN_TEST(spindle_speed_without_spindle_stays_modal);
    RUN_TEST(spindle_start_without_rpm_is_an_error);
    RUN_TEST(homing_command_carries_axis_selection);
    RUN_TEST(arc_quarter_circle_plan_geometry_and_feed);
    RUN_TEST(arc_cw_half_circle_and_full_circle);
    RUN_TEST(arc_incremental_mode_and_errors);
    RUN_TEST(homing_resets_modal_position_for_subsequent_moves);
    RUN_TEST(null_arguments_are_reported);

    return test_summary("motion_cmd_builder");
}
