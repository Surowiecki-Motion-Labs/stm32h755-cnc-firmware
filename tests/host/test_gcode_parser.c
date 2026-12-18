#include "test_util.h"
#include "gcode_parser.h"

static void parses_basic_linear_move(void)
{
    g_cmd_t cmd;

    CHECK_EQ(parse_line("G1 X10000 Y-5000 Z250 F1000;", &cmd), PARSE_OK);
    CHECK(cmd.has_motion_code);
    CHECK_EQ(cmd.motion_code, G_MOTION_G1);
    CHECK(cmd.param.has_x);
    CHECK_EQ(cmd.param.x_um, 10000);
    CHECK(cmd.param.has_y);
    CHECK_EQ(cmd.param.y_um, -5000);
    CHECK(cmd.param.has_z);
    CHECK_EQ(cmd.param.z_um, 250);
    CHECK(cmd.param.has_f);
    CHECK_EQ(cmd.param.f, 1000);
    CHECK(!cmd.param.has_s);
    CHECK(!cmd.has_pos_mode_code);
    CHECK(!cmd.has_spindle_code);
}

static void parses_rapid_and_signed_numbers(void)
{
    g_cmd_t cmd;

    CHECK_EQ(parse_line("G0 X+100;", &cmd), PARSE_OK);
    CHECK_EQ(cmd.motion_code, G_MOTION_G0);
    CHECK_EQ(cmd.param.x_um, 100);

    CHECK_EQ(parse_line("G1 Y-0 Z-250;", &cmd), PARSE_OK);
    CHECK_EQ(cmd.param.y_um, 0);
    CHECK_EQ(cmd.param.z_um, -250);
}

static void accepts_lowercase_and_whitespace(void)
{
    g_cmd_t cmd;

    CHECK_EQ(parse_line("  g1   x420   f60 ;", &cmd), PARSE_OK);
    CHECK_EQ(cmd.motion_code, G_MOTION_G1);
    CHECK(cmd.param.has_x);
    CHECK_EQ(cmd.param.x_um, 420);
    CHECK_EQ(cmd.param.f, 60);
}

static void parses_position_modes(void)
{
    g_cmd_t cmd;

    CHECK_EQ(parse_line("G90;", &cmd), PARSE_OK);
    CHECK(cmd.has_pos_mode_code);
    CHECK_EQ(cmd.pos_mode_code, G_POS_G90);

    CHECK_EQ(parse_line("G91;", &cmd), PARSE_OK);
    CHECK(cmd.has_pos_mode_code);
    CHECK_EQ(cmd.pos_mode_code, G_POS_G91);

    CHECK_EQ(parse_line("G90 G1 X10 F100;", &cmd), PARSE_OK);
    CHECK(cmd.has_pos_mode_code);
    CHECK(cmd.has_motion_code);
    CHECK_EQ(cmd.motion_code, G_MOTION_G1);
}

static void parses_homing_with_axis_selection(void)
{
    g_cmd_t cmd;

    CHECK_EQ(parse_line("G28;", &cmd), PARSE_OK);
    CHECK(cmd.has_motion_code);
    CHECK_EQ(cmd.motion_code, G_MOTION_G28);
    CHECK(!cmd.param.axis_select_x);
    CHECK(!cmd.param.axis_select_y);
    CHECK(!cmd.param.axis_select_z);

    CHECK_EQ(parse_line("G28 X Z;", &cmd), PARSE_OK);
    CHECK(cmd.param.axis_select_x);
    CHECK(!cmd.param.axis_select_y);
    CHECK(cmd.param.axis_select_z);
    CHECK(!cmd.param.has_x);
    CHECK(!cmd.param.has_z);
}

static void parses_spindle_commands(void)
{
    g_cmd_t cmd;

    CHECK_EQ(parse_line("M3 S12000;", &cmd), PARSE_OK);
    CHECK(cmd.has_spindle_code);
    CHECK_EQ(cmd.spindle_code, G_SPINDLE_M3);
    CHECK(cmd.param.has_s);
    CHECK_EQ(cmd.param.s_rpm, 12000);

    CHECK_EQ(parse_line("M4;", &cmd), PARSE_OK);
    CHECK_EQ(cmd.spindle_code, G_SPINDLE_M4);

    CHECK_EQ(parse_line("M5;", &cmd), PARSE_OK);
    CHECK_EQ(cmd.spindle_code, G_SPINDLE_M5);

    CHECK_EQ(parse_line("S5000;", &cmd), PARSE_OK);
    CHECK(!cmd.has_spindle_code);
    CHECK(cmd.param.has_s);
    CHECK_EQ(cmd.param.s_rpm, 5000);
}

static void rejects_syntax_errors(void)
{
    g_cmd_t cmd;

    CHECK_EQ(parse_line("G1 X10", &cmd), PARSE_MISSING_END);
    CHECK_EQ(parse_line(";", &cmd), PARSE_EMPTY);
    CHECK_EQ(parse_line("G4 X10;", &cmd), PARSE_UNSUPPORTED);
    CHECK_EQ(parse_line("G1 X10 X20;", &cmd), PARSE_DUPLICATE_PARAM);
    CHECK_EQ(parse_line("G1 X10 F100 F200;", &cmd), PARSE_DUPLICATE_PARAM);
    CHECK_EQ(parse_line("G1 Xabc;", &cmd), PARSE_INVALID_NUMBER);
    CHECK_EQ(parse_line("G;", &cmd), PARSE_INVALID_NUMBER);
    CHECK_EQ(parse_line("G1 K10;", &cmd), PARSE_INVALID);
    CHECK_EQ(parse_line("G1 X10 G0 Y5;", &cmd), PARSE_UNSUPPORTED);
    CHECK_EQ(parse_line("M3 M5;", &cmd), PARSE_UNSUPPORTED);
}

static void parses_arcs_with_ij(void)
{
    g_cmd_t cmd;

    CHECK_EQ(parse_line("G2 X1000 Y0 I500 J-250 F600;", &cmd), PARSE_OK);
    CHECK(cmd.has_motion_code);
    CHECK_EQ(cmd.motion_code, G_MOTION_G2);
    CHECK(cmd.param.has_x);
    CHECK_EQ(cmd.param.x_um, 1000);
    CHECK(cmd.param.has_y);
    CHECK_EQ(cmd.param.y_um, 0);
    CHECK(cmd.param.has_i);
    CHECK_EQ(cmd.param.i_um, 500);
    CHECK(cmd.param.has_j);
    CHECK_EQ(cmd.param.j_um, -250);
    CHECK(cmd.param.has_f);
    CHECK_EQ(cmd.param.f, 600);
    CHECK(!cmd.param.has_z);

    /* full circle without X/Y and with lowercase params */
    CHECK_EQ(parse_line("g3 i-1000 j0 f600;", &cmd), PARSE_OK);
    CHECK_EQ(cmd.motion_code, G_MOTION_G3);
    CHECK(!cmd.param.has_x);
    CHECK(!cmd.param.has_y);
    CHECK(cmd.param.has_i);
    CHECK_EQ(cmd.param.i_um, -1000);
    CHECK(cmd.param.has_j);
    CHECK_EQ(cmd.param.j_um, 0);
}

static void rejects_invalid_parameter_combinations(void)
{
    g_cmd_t cmd;

    CHECK_EQ(parse_line("G1 X10 S100;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G1 X;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G28 X10;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G28 F100;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("M3 X10;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("M5 S100;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("S100 X10;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G90 S100;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);

    /* arc validation: I/J required for G2/G3, zero radius rejected */
    CHECK_EQ(parse_line("G2 X10;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G3 X10 F100;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G2 X10 I0 J0 F100;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G2 X10 I10 J0 Z5 F100;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G2 X10 I10 J0 S100 F100;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G1 X10 I5 J0 F100;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G28 I10 J0;", &cmd), PARSE_INVALID_PARAM_FOR_CMD);
    CHECK_EQ(parse_line("G2 X10 I10 I20 J0 F100;", &cmd), PARSE_DUPLICATE_PARAM);
}

static void rejects_null_input(void)
{
    g_cmd_t cmd;

    CHECK_EQ(parse_line(0, &cmd), PARSE_INVALID);
    CHECK_EQ(parse_line("G1 X10;", 0), PARSE_INVALID);
}

int main(void)
{
    RUN_TEST(parses_basic_linear_move);
    RUN_TEST(parses_rapid_and_signed_numbers);
    RUN_TEST(accepts_lowercase_and_whitespace);
    RUN_TEST(parses_position_modes);
    RUN_TEST(parses_homing_with_axis_selection);
    RUN_TEST(parses_spindle_commands);
    RUN_TEST(parses_arcs_with_ij);
    RUN_TEST(rejects_syntax_errors);
    RUN_TEST(rejects_invalid_parameter_combinations);
    RUN_TEST(rejects_null_input);

    return test_summary("gcode_parser");
}
