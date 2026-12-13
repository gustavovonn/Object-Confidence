#include "tracker/Predictor.h"

#include "tracker/KalmanCtraPredictor.h"
#include "tracker/PontualCtraPredictor.h"
#include "tracker/Tracker.h"
#include "tracker/WindowedCtraPredictor.h"

std::unique_ptr<Predictor> createPredictor(const Tracker::Params& params)
{
    switch (params.predictor) {
        case PredictorKind::WindowedCtra: return std::make_unique<WindowedCtraPredictor>();
        case PredictorKind::PontualCtra: return std::make_unique<PontualCtraPredictor>();
        default: return std::make_unique<KalmanCtraPredictor>(params.kalman);
    }
}
