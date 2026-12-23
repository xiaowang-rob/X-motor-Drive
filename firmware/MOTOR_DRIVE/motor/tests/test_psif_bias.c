#include "mc_psif_replay.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    // Synthetic reference only. A slope error is indistinguishable from flux
    // in a single speed sweep, even when all window residuals are small.
    const float psi = .0091f;
    for (int dir = -1; dir <= 1; dir += 2) {
        for (int i = 0; i < 3; ++i) {
            tPsifReplay r;
            psif_replay_reset(&r, dir);
            for (int stage = 1; stage <= 4; ++stage) {
                float speed = 75.f * stage;
                float fraction = (stage - 1) / 3.f;
                float bias = .05f;
                if (i == 1) bias += .030f * fraction;
                if (i == 2) bias -= (.09014171f - .07519174f) * .5f * fraction;
                for (int n = 1; n <= 3; ++n)
                    psif_replay_window(&r, stage, n, stage, ((stage-1)*5U+n)*200000U,
                                       true, dir*speed, dir*(psi*speed+bias));
            }
            assert(r.status == PSIF_REPLAY_CANDIDATE);
            float delta = r.psi_wb - psi;
            float expected = i == 0 ? 0.f : (i == 1 ? .030f : -.01494997f*.5f) / 225.f;
            assert(fabsf(delta - expected) < 1e-7f);
            printf("dir=%d case=%d psi=%.6f mWb delta=%+.4f%% mse=%.8g\n",
                   dir, i, 1000.f*r.psi_wb, 100.f*delta/psi, r.mse_v2);
        }
    }
    return 0;
}
