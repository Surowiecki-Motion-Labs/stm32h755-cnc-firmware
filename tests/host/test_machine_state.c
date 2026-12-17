#include "test_util.h"
#include "machine_state.h"

static void defaults_are_sane(void)
{
    m_state_t state;

    m_state_init(&state);

    CHECK_EQ(state.pos_mode, M_POS_ABS);
    CHECK_EQ(state.x_um, 0);
    CHECK_EQ(state.y_um, 0);
    CHECK_EQ(state.z_um, 0);
    CHECK_EQ(state.feed, 0);
    CHECK_EQ(state.feed_valid, 0);
    CHECK_EQ(state.spindle_on, 0);
    CHECK_EQ(state.spindle_rpm, 0);
    CHECK_EQ(state.spindle_rpm_valid, 0);
    CHECK_EQ(state.spindle_dir, M_SP_DIR_CW);
}

static void position_round_trip(void)
{
    m_state_t state;
    int32_t x = 0;
    int32_t y = 0;
    int32_t z = 0;

    m_state_init(&state);
    m_state_set_pos(&state, 1234, -5678, 42);
    m_state_get_pos(&state, &x, &y, &z);

    CHECK_EQ(x, 1234);
    CHECK_EQ(y, -5678);
    CHECK_EQ(z, 42);
}

static void position_mode_round_trip(void)
{
    m_state_t state;

    m_state_init(&state);
    CHECK_EQ(m_state_get_pos_m(&state), M_POS_ABS);

    m_state_set_pos_m(&state, M_POS_INCR);
    CHECK_EQ(m_state_get_pos_m(&state), M_POS_INCR);
}

static void feed_tracks_validity(void)
{
    m_state_t state;

    m_state_init(&state);
    CHECK_EQ(m_state_has_feed(&state), 0);
    CHECK_EQ(m_state_get_feed(&state), 0);

    m_state_set_feed(&state, 1500);
    CHECK_EQ(m_state_has_feed(&state), 1);
    CHECK_EQ(m_state_get_feed(&state), 1500);
}

static void spindle_fields_are_stored(void)
{
    m_state_t state;

    m_state_init(&state);
    CHECK_EQ(m_state_is_sp_on(&state), 0);
    CHECK_EQ(m_state_has_sp_rpm(&state), 0);

    m_state_set_sp(&state, 1, 12000, M_SP_DIR_CCW);
    CHECK_EQ(m_state_is_sp_on(&state), 1);
    CHECK_EQ(m_state_has_sp_rpm(&state), 1);
    CHECK_EQ(m_state_get_sp_rpm(&state), 12000);
    CHECK_EQ(m_state_get_sp_dir(&state), M_SP_DIR_CCW);

    m_state_set_sp_on(&state, 0);
    CHECK_EQ(m_state_is_sp_on(&state), 0);

    m_state_set_sp_rpm(&state, 5000);
    CHECK_EQ(m_state_get_sp_rpm(&state), 5000);
    CHECK_EQ(m_state_has_sp_rpm(&state), 1);
}

static void null_state_is_ignored(void)
{
    int32_t x = 7;
    int32_t y = 7;
    int32_t z = 7;

    m_state_init(0);
    m_state_set_pos(0, 1, 2, 3);
    m_state_get_pos(0, &x, &y, &z);
    m_state_set_feed(0, 100);
    m_state_set_sp(0, 1, 1000, M_SP_DIR_CCW);
    CHECK_EQ(m_state_get_pos_m(0), M_POS_ABS);
    CHECK_EQ(m_state_has_feed(0), 0);
    CHECK_EQ(m_state_is_sp_on(0), 0);
    CHECK_EQ(m_state_has_sp_rpm(0), 0);
    CHECK_EQ(m_state_get_sp_dir(0), M_SP_DIR_CW);
    CHECK_EQ(x, 7);
    CHECK_EQ(y, 7);
    CHECK_EQ(z, 7);
}

int main(void)
{
    RUN_TEST(defaults_are_sane);
    RUN_TEST(position_round_trip);
    RUN_TEST(position_mode_round_trip);
    RUN_TEST(feed_tracks_validity);
    RUN_TEST(spindle_fields_are_stored);
    RUN_TEST(null_state_is_ignored);

    return test_summary("machine_state");
}
