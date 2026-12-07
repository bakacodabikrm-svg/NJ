/* Shared nominal arena and independent range ray caster for the host tests. */
static float minf_local(float a, float b) { return a < b ? a : b; }
/* In the ideal drive fixture each measured wheel follows its last RPM command. */
static void wheel_feedback(const NavConfig *c, const NavOutput *out, NavInput *in) {
    float peak = 0;
    for (unsigned w = 0; w < NAV_WHEEL_COUNT; ++w) {
        float rpm = fabsf(out->rpm[w]);
        if (rpm > peak)
            peak = rpm;
    }
    in->peak_wheel_mm_s = peak * c->wheel_diameter * (3.14159265f / 60.f);
    in->vx_mm_s = out->vx_mm_s;
    in->vy_mm_s = out->vy_mm_s;
}
/* Independent axial ray cast using the six official ridge rectangles. */
static float ray(const NavConfig *c, float x, float y, int dir) {
    int i;
    float d;
    if (dir == NAV_REAR)
        d = y < 0 ? 1.e6f : x;
    else if (dir == NAV_FRONT)
        d = y < 0 ? 1.e6f : 3000.f - x;
    else if (dir == NAV_LEFT)
        d = 4600 - y;
    else
        d = x <= 400 ? 1.e6f : y;
    for (i = 0; i < 6; i++) {
        float r0 = (i == 3) ? 600.f : 400.f, r1 = 3000 - r0, b = 400.f + 700.f * i, t = b + 300;
        if (y >= b && y <= t) {
            if (dir == NAV_FRONT && x < r0)
                d = minf_local(d, r0 - x);
            if (dir == NAV_REAR && x > r1)
                d = minf_local(d, x - r1);
        }
        if (x >= r0 && x <= r1) {
            if (dir == NAV_LEFT && y < b)
                d = minf_local(d, b - y);
            if (dir == NAV_RIGHT && y > t)
                d = minf_local(d, y - t);
        }
    }
    return d - c->sensor_offset[dir];
}
static void ranges(const NavConfig *c, NavInput *in, float x, float y) {
    int j;
    for (j = 0; j < 4; j++) {
        float d = ray(c, x, y, j);
        in->range[j].kind = d > 2600 ? NAV_NO_RETURN : NAV_HIT;
        in->range[j].mm = d > 2600 ? 0 : d;
        in->range[j].stamp_ms = in->now_ms;
    }
}
static int geometry(const NavConfig *c, float x, float y) {
    int i;
    float hx = c->body_length / 2, hy = c->body_width / 2;
    CHECK(x >= hx && x <= 3000 - hx && y <= 4600 - hy && y >= -1000 + hy);
    if (y - hy < 0)
        CHECK(x + hx <= 400);
    for (i = 0; i < 6; i++) {
        float r = (i == 3) ? 600.f : 400.f, b = 400.f + 700.f * i;
        CHECK(x + hx <= r || x - hx >= 3000 - r || y + hy <= b || y - hy >= b + 300);
    }
    return 0;
}
