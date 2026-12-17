#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>
#include "DSP/Detector.h"
#include "DSP/GainComputer.h"
#include "DSP/Ballistics.h"
#include "DSP/CompressorCore.h"
#include "DSP/ParallelMix.h"
#include "DSP/BusChain.h"
#include <string>
#include <thread>
#include "DSP/Meter.h"
#include "DSP/TripleBuffer.h"
#include "DSP/EnvelopeLane.h"
#include "DSP/EnvelopeSerialization.h"
#include "DSP/EnvelopeController.h"

static int gFailures = 0;

#define CHECK(cond, msg)                                                     \
    do {                                                                     \
        if (cond) {                                                          \
            std::cout << "[PASS] " << (msg) << "\n";                         \
        } else {                                                             \
            std::cout << "[FAIL] " << (msg) << " (" << #cond << ")\n";       \
            ++gFailures;                                                     \
        }                                                                    \
    } while (0)

static void runStabilityTest(double sr, const char* label) {
    dsp::Detector det;
    dsp::PeakFollowerDb peak;
    dsp::Ballistics bal;
    peak.prepare(sr, 20.0f);
    bal.prepare(sr);
    bal.updateCoefficients(0.1f, 0.3f, 9.0f);

    float appliedGrPrev = 0.0f;
    std::vector<float> grHistory;
    const int totalSamples = static_cast<int>(sr * 0.05);
    const int measureStart = static_cast<int>(sr * 0.035);

    for (int i = 0; i < totalSamples; ++i) {
        float x = 0.5f;
        float inputPeakDb = peak.processSample(det.processSample(x));
        float levelDb = std::max(dsp::Detector::kFloorDb, inputPeakDb - appliedGrPrev);
        float targetGr = dsp::GainComputer::computeGainReductionDb(levelDb, -20.0f, 10.0f, true);
        float gr = bal.processSample(targetGr, false);
        appliedGrPrev = gr;
        if (i >= measureStart) grHistory.push_back(gr);
    }
    float minGr = *std::min_element(grHistory.begin(), grHistory.end());
    float maxGr = *std::max_element(grHistory.begin(), grHistory.end());
    std::cout << label << " ripple: " << (maxGr - minGr) << " dB\n";
    CHECK((maxGr - minGr) < 0.01f, label);
}

#include <cstdio>
namespace newenv {
using namespace dsp;
static const double SR=44100;
static float rmsDb(const float* x,int a,int b){ double s=0; for(int i=a;i<b;++i) s+=x[i]*x[i]; return 10.f*std::log10((float)(s/(b-a))+1e-20f); }
// run: input sine of amplitude dB per sample range, return output channel 0
static std::vector<float> run(BusChain& bc, BusChainParams p, const std::vector<float>& ampDb, int block=512){
  int n=(int)ampDb.size(); std::vector<float> out(n);
  for(int s=0;s<n;s+=block){ int m=std::min(block,n-s); juce::AudioBuffer<float> b(2,m);
    for(int i=0;i<m;++i){ float a=std::pow(10.f,ampDb[s+i]/20.f); float v=a*(float)std::sin(6.2831853*1000.0*(s+i)/SR); b.setSample(0,i,v); b.setSample(1,i,v);}    
    bc.processBlock(b,nullptr,nullptr,p); for(int i=0;i<m;++i) out[s+i]=b.getSample(0,i);} return out; }
static void setLane(BusChain& bc, const EnvelopeLaneData& l){ bc.getEnvelopeTripleBuffer().getWriteBuffer()=l; bc.getEnvelopeTripleBuffer().publish(); }

static void shapeAndQuiet() {
  for(int stage : {0,2}){
    std::printf("=== stage %d\n",stage);
    // ---- Quiet end to end
    { BusChain bc; bc.prepare(SR,512); BusChainParams p; p.osStage=stage; p.comp.thresholdDb=0; p.comp.ratio=2; p.comp.makeupDb=0;
      p.floorDb=-40; p.quietDb=12;
      std::vector<float> in(44100,-60.f); auto o=run(bc,p,in);
      double si=0; for(int i=30000;i<44000;++i){ double v=std::pow(10.0,-60/20.0)*std::sin(6.2831853*1000.0*i/SR); si+=v*v;} float inDb=10*std::log10(si/14000);
      float gain=rmsDb(o.data(),30000,44000)-inDb; std::printf("  quiet -60 dB gain %.2f dB\n",gain);
      CHECK(std::fabs(gain-12.f)<1.0f,"quiet +12: -60 dB sine raised by 12 dB +/-1");
      BusChain bc2; bc2.prepare(SR,512); std::vector<float> in2(44100,-20.f); auto o2=run(bc2,p,in2);
      double s2=0; for(int i=30000;i<44000;++i){ double v=std::pow(10.0,-20/20.0)*std::sin(6.2831853*1000.0*i/SR); s2+=v*v;} float in2Db=10*std::log10(s2/14000);
      float g2=rmsDb(o2.data(),30000,44000)-in2Db; std::printf("  quiet -20 dB gain %.2f dB\n",g2);
      CHECK(std::fabs(g2)<0.3f,"quiet: -20 dB sine unchanged +/-0.3");
      p.quietDb=-12; BusChain bc3; bc3.prepare(SR,512); auto o3=run(bc3,p,in); float g3=rmsDb(o3.data(),30000,44000)-inDb; std::printf("  quiet -12 gain %.2f dB\n",g3);
      CHECK(std::fabs(g3+12.f)<1.0f,"quiet -12: -60 dB sine lowered by 12 dB +/-1");
    }
    // ---- Shape end to end: curve (0,1) (0.5,0.25) (1,1), depth 12, time 400 ms; thr -20; input -6 dB burst
    { BusChain bc; bc.prepare(SR,512); EnvelopeLaneData l; l.numPoints=3; l.points[0]={0.f,1.f,CurveShape::Linear}; l.points[1]={0.5f,0.25f,CurveShape::Linear}; l.points[2]={1.f,1.f,CurveShape::Linear}; setLane(bc,l);
      BusChainParams p; p.osStage=stage; p.shapeMode=true; p.envTimeMs=400; p.depthDb=12; p.comp.thresholdDb=-20; p.comp.makeupDb=0; p.comp.autoMakeup=true; p.floorDb=-50; p.quietDb=0;
      int total=44100; std::vector<float> in(total,-80.f); int on=4410, len=(int)(0.2*SR); // burst shorter than env: 200 ms
      for(int i=on;i<on+len;++i) in[i]=-6.f; auto o=run(bc,p,in);
      auto g=[&](double ms){ int c=on+(int)(ms*SR/1000.0); int a=c-220,b=c+220; double si=0; for(int i=a;i<b;++i){ double v=std::pow(10.0,-6/20.0)*std::sin(6.2831853*1000.0*i/SR); si+=v*v;} return rmsDb(o.data(),a,b)-10*std::log10(si/(b-a)); };
      float g0=g(5),g100=g(100),g190=g(190); std::printf("  shape gain @5ms %.2f @100ms %.2f @190ms %.2f dB (curve: 0 -> -9 at 200ms)\n",g0,g100,g190);
      CHECK(std::fabs(g100-(-4.5f))<0.6f,"shape: at 25% of the curve (100 ms) output is -4.5 dB +/-0.6");
      CHECK(std::fabs(g190-(-8.55f))<0.7f,"shape: at 47.5% of the curve (190 ms) output is -8.55 dB +/-0.7");
      CHECK(g0>-2.5f,"shape: start of curve near 0 dB");
            // finish-the-curve: burst ended at 200 ms, curve (400 ms) must keep going and come back to unity
      }
    // ---- Finish the curve: burst 200 ms at -6 dB, then a -30 dB tone (below threshold) continues; curve (400 ms) must keep playing
    { BusChain bc; bc.prepare(SR,512); EnvelopeLaneData l; l.numPoints=3; l.points[0]={0.f,1.f,CurveShape::Linear}; l.points[1]={0.5f,0.25f,CurveShape::Linear}; l.points[2]={1.f,1.f,CurveShape::Linear}; setLane(bc,l);
      BusChainParams p; p.osStage=stage; p.shapeMode=true; p.envTimeMs=400; p.depthDb=12; p.comp.thresholdDb=-20; p.comp.makeupDb=0; p.comp.autoMakeup=false; p.floorDb=-80; p.quietDb=0;
      int on=4410,len=(int)(0.2*SR); std::vector<float> in(44100,-30.f); for(int i=on;i<on+len;++i) in[i]=-6.f; auto o=run(bc,p,in);
      auto g=[&](double ms){ int c=on+(int)(ms*SR/1000.0); int a=c-220,b=c+220; double si=0; for(int i=a;i<b;++i){ double lv=(i<on+len)?-6:-30; double v=std::pow(10.0,lv/20.0)*std::sin(6.2831853*1000.0*i/SR); si+=v*v;} return rmsDb(o.data(),a,b)-10*std::log10(si/(b-a)); };
      float g300=g(300),g380=g(380),g600=g(600); std::printf("  finish-curve gain @300ms %.2f (exp -4.5) @380ms %.2f (exp -0.9) @600ms %.2f (exp 0)\n",g300,g380,g600);
      CHECK(std::fabs(g300+4.5f)<0.8f,"finish the curve: burst ended at 200 ms but curve keeps going (-4.5 dB at 300 ms)");
      CHECK(std::fabs(g380+0.9f)<0.8f,"finish the curve: -0.9 dB at 380 ms");
      CHECK(std::fabs(g600)<0.3f,"finish the curve: back to unity after the curve ends");
    }
    // ---- Hold: long burst, curve 100 ms, must hold at highest y (1.0 here -> 0 dB if curve peaks at 1)
    { BusChain bc; bc.prepare(SR,512); EnvelopeLaneData l; l.numPoints=3; l.points[0]={0.f,0.5f,CurveShape::Linear}; l.points[1]={0.4f,0.8f,CurveShape::Linear}; l.points[2]={1.f,0.3f,CurveShape::Linear}; setLane(bc,l);
      BusChainParams p; p.osStage=stage; p.shapeMode=true; p.envTimeMs=100; p.depthDb=20; p.comp.thresholdDb=-20; p.comp.autoMakeup=false; p.comp.makeupDb=0;
      std::vector<float> in(44100,-80.f); for(int i=4410;i<4410+22050;++i) in[i]=-6.f; auto o=run(bc,p,in);
      int a=4410+(int)(0.30*SR), b=a+4410; double si=0; for(int i=a;i<b;++i){ double v=std::pow(10.0,-6/20.0)*std::sin(6.2831853*1000.0*i/SR); si+=v*v;} float gh=rmsDb(o.data(),a,b)-10*std::log10(si/(b-a));
      float expect=-20.f*(1.f-0.8f); std::printf("  hold gain %.2f dB, expected %.2f\n",gh,expect);
      CHECK(std::fabs(gh-expect)<0.6f,"shape: held at the loudest curve point while still above threshold");
      int a2=4410+22050+(int)(0.15*SR); float gAfter=rmsDb(o.data(),a2,a2+2205); std::printf("  after burst end level %.1f dB (silence)\n",gAfter);
    }
    // ---- Normal mode with shape engine present stays untouched; switching mid-stream: no big jump
    { BusChain bc; bc.prepare(SR,512); BusChainParams p; p.osStage=stage; p.comp.thresholdDb=-20; p.comp.ratio=4;
      std::vector<float> in(44100,-20.f); auto o1=run(bc,p,std::vector<float>(in.begin(),in.begin()+22050));
      p.shapeMode=true; p.envTimeMs=200; p.depthDb=12; auto o2=run(bc,p,std::vector<float>(in.begin(),in.begin()+22050));
      float maxStep=0; float prev=o1.back(); for(float v:o2){ maxStep=std::max(maxStep,std::fabs(v-prev)); prev=v; }
      std::printf("  mode switch max sample step %.4f\n",maxStep);
      CHECK(maxStep<0.2f,"switching Normal->Shape mid-stream: no click (step < 0.2)");
    }
    // ---- NaN recovery
    { BusChain bc; bc.prepare(SR,512); BusChainParams p; p.osStage=stage; p.shapeMode=true; p.quietDb=6;
      juce::AudioBuffer<float> b(2,512); for(int i=0;i<512;++i){ b.setSample(0,i,NAN); b.setSample(1,i,INFINITY);} bc.processBlock(b,nullptr,nullptr,p);
      std::vector<float> in(8192,-20.f); auto o=run(bc,p,in); bool ok=true; for(size_t i=512;i<o.size();++i) if(!std::isfinite(o[i])) ok=false; // first block flushes the oversampler filters (same as the verified build)
      CHECK(ok,"shape+quiet: NaN/Inf input recovers to finite output"); }
  }
}

static void controllerAndState() {
  BusChain bc; bc.prepare(44100,512); EnvelopeController ctl(bc.getEnvelopeTripleBuffer());
  auto m=ctl.getMasterCopy(); CHECK(m.numPoints==3,"default curve has 3 points");
  CHECK(std::fabs(m.points[1].value01-0.35f)<1e-6f,"default dip is 0.35");
  // add points too close to neighbours are refused / spaced
  int n0=ctl.getMasterCopy().numPoints; ctl.addPoint(0.3005f,0.5f); auto a=ctl.getMasterCopy();
  bool spaced=true; for(int i=1;i<a.numPoints;++i) if(a.points[i].fracPos-a.points[i-1].fracPos<0.002f-1e-6f) spaced=false;
  CHECK(spaced,"addPoint keeps a minimum gap to both neighbours");
  CHECK(a.numPoints==n0||a.numPoints==n0+1,"addPoint add/refuse is consistent");
  // fill to max
  for(int i=0;i<200;++i) ctl.addPoint(0.01f+0.0045f*i,0.5f); CHECK(ctl.getMasterCopy().numPoints<=EnvelopeLaneData::kMaxPoints,"never exceeds 64 points");
  // publishes to audio thread
  EnvelopeLaneData l; l.numPoints=2; l.points[0]={0.f,1.f,CurveShape::Linear}; l.points[1]={1.f,0.2f,CurveShape::Linear}; ctl.setLane(l);
  const auto& seen=bc.getEnvelopeTripleBuffer().acquire(); CHECK(seen.numPoints==2,"published lane reaches the audio thread");
  // serialization round trip
  juce::ValueTree t("PARAMS"); t.addChild(envelopeToValueTree(ctl.getMasterCopy()),-1,nullptr);
  ctl.resetToDefaults(); CHECK(ctl.getMasterCopy().numPoints==3,"reset to defaults");
  restoreEnvelopesFromStateTree(t,ctl); auto r=ctl.getMasterCopy();
  CHECK(r.numPoints==2 && std::fabs(r.points[1].value01-0.2f)<1e-5f,"state round trip restores the drawn curve");
  juce::ValueTree empty("PARAMS"); restoreEnvelopesFromStateTree(empty,ctl); CHECK(ctl.getMasterCopy().numPoints==3,"state without envelope -> default curve");
}
} // namespace newenv

int main() {
    const float ratios[] = { 2.0f, 4.0f, 10.0f };
    const float expectedFF[] = { 5.0f, 7.5f, 9.0f };

    std::cout << "=== 1. GainComputer GR at Input -10 dB, Threshold -20 dB ===\n";
    for (int idx = 0; idx < 3; ++idx) {
        float r = ratios[idx];
        float grFF = dsp::GainComputer::computeGainReductionDb(-10.0f, -20.0f, r, false);
        float grFB = dsp::GainComputer::computeGainReductionDb(-10.0f, -20.0f, r, true);
        std::cout << "Ratio " << r << ":1 | FF GR: " << grFF << " dB (expected " << expectedFF[idx]
                  << " dB) | FB GR: " << grFB << " dB\n";
        CHECK(std::abs(grFF - expectedFF[idx]) < 0.001f, "FF GR matches exact 5 / 7.5 / 9 dB");
    }

    std::cout << "\n=== 2. Knee Continuity, Non-Negativity & Monotonicity ===\n";
    const float allRatios[] = { 2.0f, 3.0f, 4.0f, 6.0f, 10.0f };
    const float thresh = -20.0f;
    for (float r : allRatios) {
        float W = dsp::GainComputer::getKneeWidthDb(r);
        float leftEdge  = thresh - 0.5f * W;
        float rightEdge = thresh + 0.5f * W;
        float eps = 1e-4f;

        float jumpLeft  = std::abs(dsp::GainComputer::computeGainReductionDb(leftEdge + eps, thresh, r, false)
                                 - dsp::GainComputer::computeGainReductionDb(leftEdge - eps, thresh, r, false));
        float jumpRight = std::abs(dsp::GainComputer::computeGainReductionDb(rightEdge + eps, thresh, r, false)
                                 - dsp::GainComputer::computeGainReductionDb(rightEdge - eps, thresh, r, false));

        bool nonNeg = true;
        bool monotonic = true;
        float prevGr = 0.0f;
        for (float inDb = -60.0f; inDb <= 0.0f; inDb += 0.25f) {
            float gr = dsp::GainComputer::computeGainReductionDb(inDb, thresh, r, false);
            if (gr < 0.0f) nonNeg = false;
            if (gr + 1e-6f < prevGr) monotonic = false;
            prevGr = gr;
        }
        CHECK(jumpLeft < 0.001f && jumpRight < 0.001f, "Knee edges continuous");
        CHECK(nonNeg && monotonic, "GR >= 0 and monotonic non-decreasing");
    }

    std::cout << "\n=== 3. Steady-State Sine (+10 dB over -20 dB Threshold) ===\n";
    const double sr = 44100.0;
    const float threshDb = -20.0f;
    const float inputDb = -10.0f;
    const float inputAmp = dsp::Detector::dbToGain(inputDb);

    for (float freqHz : { 1000.0f, 40.0f }) {
        std::cout << "--- Frequency: " << freqHz << " Hz ---\n";
        for (bool isFeedback : { true, false }) {
            for (float r : ratios) {
                dsp::Detector det;
                dsp::PeakFollowerDb peak;
                dsp::Ballistics bal;
                peak.prepare(sr, 20.0f);
                bal.prepare(sr);
                const float slope = isFeedback ? (r - 1.0f) : (1.0f - 1.0f / r);
                bal.updateCoefficients(10.0f, 0.3f, slope);

                float appliedGrPrev = 0.0f;
                float outPeak = 0.0f;
                const int totalSamples = static_cast<int>(sr * 1.5);
                const int measureStart = static_cast<int>(sr * 1.0);

                for (int i = 0; i < totalSamples; ++i) {
                    float x = inputAmp * std::sin(2.0 * 3.14159265358979323846 * freqHz * i / sr);
                    float inputPeakDb = peak.processSample(det.processSample(x));
                    float levelDb = isFeedback
                        ? std::max(dsp::Detector::kFloorDb, inputPeakDb - appliedGrPrev)
                        : inputPeakDb;
                    float targetGr = dsp::GainComputer::computeGainReductionDb(levelDb, threshDb, r, isFeedback);
                    float gr = bal.processSample(targetGr, false);
                    appliedGrPrev = gr;
                    float y = x * dsp::Detector::dbToGain(-gr);
                    if (i >= measureStart) outPeak = std::max(outPeak, std::abs(y));
                }
                // Exact 20*log10 for test measurement
                float outDb = 20.0f * std::log10(std::max(1e-12f, outPeak));
                float measuredRatio = (inputDb - threshDb) / std::max(0.001f, (outDb - threshDb));

                float tol = 0.15f;
                if (freqHz < 100.0f) {
                    tol = (r >= 10.0f) ? 1.5f : (r >= 4.0f ? 0.4f : 0.2f);
                } else {
                    tol = (r >= 10.0f) ? 0.5f : 0.15f;
                }

                std::cout << (isFeedback ? "[FB] " : "[FF] ")
                          << "Labeled: " << r << ":1 | Measured: " << measuredRatio << ":1\n";
                CHECK(std::abs(measuredRatio - r) <= tol, "Measured ratio within tolerance");
            }
        }
    }

    std::cout << "\n=== 4. Block-Processing Test (CompressorCore) ===\n";
    {
        dsp::CompressorCore core;
        core.prepare(sr);
        dsp::CompressorParams p;
        p.thresholdDb = -20.0f;
        p.ratio = 4.0f;
        p.attackMs = 10.0f;
        p.releaseSec = 0.3f;

        const int blockSize = 512;
        std::vector<float> L(blockSize), R(blockSize);
        float outPeak = 0.0f;
        int sampleIdx = 0;
        for (int b = 0; b < 130; ++b) {
            for (int i = 0; i < blockSize; ++i) {
                float s = inputAmp * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * sampleIdx++ / sr);
                L[i] = s;
                R[i] = s;
            }
            core.processBlock(L.data(), R.data(), blockSize, p);
            if (b >= 90) {
                for (float s : L) outPeak = std::max(outPeak, std::abs(s));
            }
        }
        float outDb = 20.0f * std::log10(std::max(1e-12f, outPeak));
        float measuredRatio = (inputDb - threshDb) / std::max(0.001f, (outDb - threshDb));
        std::cout << "CompressorCore 4:1 block test | Measured: " << measuredRatio << ":1\n";
        CHECK(std::abs(measuredRatio - 4.0f) <= 0.15f, "CompressorCore block-processing ratio");
    }

    std::cout << "\n=== 5. Stability Tests (10:1, 0.1 ms Attack) ===\n";
    runStabilityTest(44100.0, "Stability 1x (44.1 kHz)");
    runStabilityTest(352800.0, "Stability 8x (352.8 kHz)");

    std::cout << "\n=== 6. Auto-Release: Short Burst vs Sustained Signal (CompressorCore) ===\n";
    {
        auto measureGrAt150ms = [&](int burstSamples) {
            dsp::CompressorCore core;
            core.prepare(sr);
            dsp::CompressorParams p;
            p.thresholdDb = -20.0f;
            p.ratio = 10.0f;
            p.attackMs = 0.1f;
            p.autoRelease = true;

            const int probeOffset = burstSamples + static_cast<int>(sr * 0.15);
            const int total = probeOffset + 64;
            std::vector<float> L(total, 0.0f), R(total, 0.0f);

            const float loudAmp  = dsp::Detector::dbToGain(-5.0f);
            const float probeAmp = dsp::Detector::dbToGain(-35.0f); // Below -20 dB threshold
            for (int i = 0; i < burstSamples; ++i) {
                L[i] = R[i] = loudAmp * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            }
            for (int i = probeOffset; i < total; ++i) {
                L[i] = R[i] = probeAmp * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            }
            core.processBlock(L.data(), R.data(), total, p);
            float outPeak = 0.0f;
            for (int i = probeOffset; i < total; ++i) outPeak = std::max(outPeak, std::abs(L[i]));
            float outDb = 20.0f * std::log10(std::max(1e-12f, outPeak));
            return -35.0f - outDb; // Applied GR in dB
        };

        float grShort = measureGrAt150ms(static_cast<int>(sr * 0.01)); // 10 ms burst
        float grLong  = measureGrAt150ms(static_cast<int>(sr * 0.60)); // 600 ms sustained
        std::cout << "GR 150 ms after 10 ms burst: " << grShort << " dB | after 600 ms: " << grLong << " dB\n";
        CHECK(grShort < 4.0f, "Short burst (10 ms) GR at 150 ms < 4 dB");
        float gr2s  = measureGrAt150ms(static_cast<int>(sr * 2.00));
        std::cout << "GR 150 ms after 2 s: " << gr2s << " dB\n";
        CHECK(grLong > 8.0f, "600 ms signal GR at 150 ms > 8 dB");
        CHECK(gr2s > 11.0f, "2 s signal GR at 150 ms > 11 dB");
    }

    std::cout << "\n=== 7. Auto-Makeup Verification (-12 dB Threshold) ===\n";
    for (float r : ratios) {
        for (bool autoMk : { false, true }) {
            dsp::CompressorCore core;
            core.prepare(sr);
            dsp::CompressorParams p;
            p.thresholdDb = -12.0f;
            p.ratio = r;
            p.autoMakeup = autoMk;

            const int N = static_cast<int>(sr * 1.0);
            std::vector<float> L(N), R(N);
            float inAmp = dsp::Detector::dbToGain(-6.0f);
            for (int i = 0; i < N; ++i) {
                L[i] = R[i] = inAmp * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            }
            core.processBlock(L.data(), R.data(), N, p);
            float outPeak = 0.0f;
            for (int i = N - 4096; i < N; ++i) outPeak = std::max(outPeak, std::abs(L[i]));
            float outDb = 20.0f * std::log10(std::max(1e-12f, outPeak));
            std::cout << "Ratio " << r << ":1 | AutoMakeup=" << (autoMk ? "ON " : "OFF")
                      << " | In: -6.0 dB | Out: " << outDb << " dB\n";
        }
    }

    std::cout << "\n=== 8. Parallel Mix (Bit-Identical 0%/100% & Smoothed Step) ===\n";
    {
        dsp::ParallelMix pm;
        pm.prepare(sr, 64);
        pm.setLatency(4);
        pm.reset(0.0f);
        std::vector<float> dryL = { 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f };
        std::vector<float> dryR = dryL;
        std::vector<float> wetL(8, 0.99f), wetR(8, 0.99f);
        pm.processBlock(dryL.data(), dryR.data(), wetL.data(), wetR.data(), nullptr, nullptr, 8, 0.0f);
        CHECK(wetL[4] == dryL[0] && wetL[7] == dryL[3], "0% mix is bit-identical to latency-delayed dry");

        std::vector<float> wetL2(8, 0.99f), wetR2(8, 0.99f);
        pm.reset(1.0f);
        pm.processBlock(dryL.data(), dryR.data(), wetL2.data(), wetR2.data(), nullptr, nullptr, 8, 1.0f);
        CHECK(wetL2[0] == 0.99f && wetL2[7] == 0.99f, "100% mix is bit-identical to wet");

        // Mix step smoothing test: 0 -> 1 on constant dry=0.0, wet=1.0
        pm.reset(0.0f);
        std::vector<float> stepDry(64, 0.0f), stepWet(64, 1.0f);
        pm.processBlock(stepDry.data(), stepDry.data(), stepWet.data(), stepWet.data(), nullptr, nullptr, 64, 1.0f);
        float maxStep = 0.0f;
        for (size_t i = 1; i < stepWet.size(); ++i)
            maxStep = std::max(maxStep, std::abs(stepWet[i] - stepWet[i - 1]));
        std::cout << "ParallelMix 0->1 max sample-to-sample jump: " << maxStep << "\n";
        CHECK(maxStep < 0.005f, "ParallelMix step is smoothed without zipper jump");
    }

    std::cout << "\n=== 9. External Sidechain (Feed-Forward) ===\n";
    {
        auto runExtSc = [&](float mainDb, float scDb) {
            dsp::CompressorCore core;
            core.prepare(sr);
            dsp::CompressorParams p;
            p.thresholdDb = -20.0f;
            p.ratio = 10.0f;
            p.extSc = true;
            const int N = static_cast<int>(sr * 0.5);
            std::vector<float> L(N), R(N), scL(N), scR(N);
            float mAmp = dsp::Detector::dbToGain(mainDb);
            float sAmp = dsp::Detector::dbToGain(scDb);
            for (int i = 0; i < N; ++i) {
                float s = std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
                L[i] = R[i] = mAmp * s;
                scL[i] = scR[i] = sAmp * s;
            }
            core.processBlock(L.data(), R.data(), N, p, scL.data(), scR.data());
            float outPeak = 0.0f;
            for (int i = N - 2048; i < N; ++i) outPeak = std::max(outPeak, std::abs(L[i]));
            return 20.0f * std::log10(std::max(1e-12f, outPeak));
        };
        float outLoudSc  = runExtSc(-30.0f, -5.0f); // Main quiet, SC loud -> compressed
        float outQuietSc = runExtSc(-5.0f, -40.0f); // Main loud, SC quiet -> uncompressed
        std::cout << "ExtSC Loud (-5 dB SC, -30 dB Main) Out: " << outLoudSc << " dB\n";
        std::cout << "ExtSC Quiet (-40 dB SC, -5 dB Main) Out: " << outQuietSc << " dB\n";
        CHECK(outLoudSc < -35.0f, "Loud external SC compresses quiet main input");
        CHECK(std::abs(outQuietSc - (-5.0f)) < 0.1f, "Quiet external SC leaves loud main uncompressed");
    }

    std::cout << "\n=== 10. Latency Measurement by Impulse (Off, 2x, 4x, 8x, 16x) ===\n";
    for (int stage = 0; stage < 5; ++stage) {
        dsp::BusChain chain;
        chain.prepare(sr, 512);
        dsp::BusChainParams bp;
        bp.osStage = stage;
        bp.comp.thresholdDb = 0.0f;

        // Prime with silent blocks
        juce::AudioBuffer<float> prime(2, 512);
        prime.clear();
        for (int k = 0; k < 4; ++k) chain.processBlock(prime, nullptr, nullptr, bp);

        juce::AudioBuffer<float> buf(2, 512);
        buf.clear();
        buf.setSample(0, 0, 1.0f);
        buf.setSample(1, 0, 1.0f);
        chain.processBlock(buf, nullptr, nullptr, bp);

        int peakIdx = 0;
        float peakVal = 0.0f;
        for (int i = 0; i < 512; ++i) {
            if (std::abs(buf.getSample(0, i)) > peakVal) {
                peakVal = std::abs(buf.getSample(0, i));
                peakIdx = i;
            }
        }
        int reported = chain.getLatencySamples(stage);
        std::cout << "Stage " << stage << " | Reported: " << reported << " | Measured: " << peakIdx
                  << " | Peak: " << peakVal << "\n";
        CHECK(std::abs(peakIdx - reported) <= 1 && peakVal > 0.5f, "Impulse latency within 1 sample and peak stable");
    }

    std::cout << "\n=== 11. Clipper Alias Test (15 kHz Sine, Amp 1.5, DFT) ===\n";
    {
        auto measureAliasDb = [&](int stage) {
            dsp::BusChain chain;
            chain.prepare(sr, 512);
            dsp::BusChainParams bp;
            bp.osStage = stage;
            bp.clipperOn = true;
            bp.comp.thresholdDb = 0.0f;

            const int N = 4096;
            juce::AudioBuffer<float> buf(2, N);
            for (int i = 0; i < N; ++i) {
                float s = 1.5f * std::sin(2.0 * 3.14159265358979323846 * 15000.0 * i / sr);
                buf.setSample(0, i, s);
                buf.setSample(1, i, s);
            }
            chain.processBlock(buf, nullptr, nullptr, bp);

            // Hann-windowed DFT on last 2048 samples
            const int M = 2048;
            const int offset = N - M;
            double fundPower = 0.0, aliasPower = 0.0;
            for (int k = 1; k < M / 2; ++k) {
                double re = 0.0, im = 0.0;
                for (int n = 0; n < M; ++n) {
                    double w = 0.5 * (1.0 - std::cos(2.0 * 3.14159265358979323846 * n / (M - 1)));
                    double x = buf.getSample(0, offset + n) * w;
                    double ang = 2.0 * 3.14159265358979323846 * k * n / M;
                    re += x * std::cos(ang);
                    im -= x * std::sin(ang);
                }
                double pwr = re * re + im * im;
                double freq = k * sr / M;
                if (std::abs(freq - 15000.0) <= 1000.0) fundPower += pwr;
                else aliasPower += pwr;
            }
            return 10.0 * std::log10(std::max(1e-18, aliasPower / std::max(1e-18, fundPower)));
        };

        double aliasDb[5];
        for (int s = 0; s < 5; ++s) {
            aliasDb[s] = measureAliasDb(s);
            std::cout << "Stage " << s << " alias energy: " << aliasDb[s] << " dB\n";
        }
        CHECK(aliasDb[3] <= aliasDb[0] - 30.0, "8x alias >= 30 dB lower than Off");
        CHECK(aliasDb[4] <= aliasDb[3] + 2.0,  "16x alias no worse than 8x + 2 dB");
    }

    std::cout << "\n=== 12. Unity-Gain Test (Threshold 0 dB, Mix 100%, Primed) ===\n";
    {
        dsp::BusChain chain;
        chain.prepare(sr, 512);
        dsp::BusChainParams bp;
        bp.osStage = 2; // 4x
        bp.comp.thresholdDb = 0.0f;
        bp.mix01 = 1.0f;

        juce::AudioBuffer<float> prime(2, 512);
        prime.clear();
        for (int k = 0; k < 4; ++k) chain.processBlock(prime, nullptr, nullptr, bp);

        const int N = 512;
        const int lat = chain.getLatencySamples(2);
        juce::AudioBuffer<float> buf(2, N);
        std::vector<float> orig(N);
        for (int i = 0; i < N; ++i) {
            orig[i] = 0.25f * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            buf.setSample(0, i, orig[i]);
            buf.setSample(1, i, orig[i]);
        }
        chain.processBlock(buf, nullptr, nullptr, bp);
        float maxErr = 0.0f;
        for (int i = lat + 64; i < N; ++i)
            maxErr = std::max(maxErr, std::abs(buf.getSample(0, i) - orig[i - lat]));
        std::cout << "Unity-gain max error (4x, half-sample offset): " << maxErr << "\n";
        CHECK(maxErr < 0.02f, "Unity-gain output matches delayed input within 0.02");
    }

    std::cout << "\n=== 13. Max Output Peak Test (Clipper On, 8x, Trim 0 dB & +6 dB) ===\n";
    {
        auto runClipPeak = [&](float trimDb) {
            dsp::BusChain chain;
            chain.prepare(sr, 512);
            dsp::BusChainParams bp;
            bp.osStage = 3;
            bp.clipperOn = true;
            bp.outputTrimDb = trimDb;
            bp.comp.thresholdDb = 0.0f;

            juce::AudioBuffer<float> buf(2, 512);
            for (int i = 0; i < 512; ++i) {
                float s = 2.0f * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
                buf.setSample(0, i, s);
                buf.setSample(1, i, s);
            }
            chain.processBlock(buf, nullptr, nullptr, bp);
            return 20.0f * std::log10(std::max(1e-12f, buf.getMagnitude(0, 0, 512)));
        };
        float peak0dB = runClipPeak(0.0f);
        float peak6dB = runClipPeak(6.0f);
        std::cout << "Clipper 8x peak | Trim 0 dB: " << peak0dB << " dBFS | Trim +6 dB: " << peak6dB << " dBFS\n";
        CHECK(peak0dB < 0.3f, "Clipper 8x Trim 0 dB peak < +0.3 dBFS");
        CHECK(peak6dB < 6.3f, "Clipper 8x Trim +6 dB peak < +6.3 dBFS");
    }

    std::cout << "\n=== 14. Oversampled Ratio & Stability (2x, 4x, 8x, 16x) ===\n";
    for (int factor : { 2, 4, 8, 16 }) {
        runStabilityTest(sr * factor, ("Stability " + std::to_string(factor) + "x").c_str());
        for (float freqHz : { 1000.0f, 40.0f }) {
            dsp::CompressorCore core;
            core.prepare(sr * factor);
            dsp::CompressorParams p;
            p.thresholdDb = -20.0f;
            p.ratio = 10.0f;
            p.attackMs = 10.0f;
            p.releaseSec = 0.3f;
            const int N = static_cast<int>(sr * factor * 1.5);
            const int measStart = static_cast<int>(sr * factor * 1.0);
            std::vector<float> L(N), R(N);
            for (int i = 0; i < N; ++i)
                L[i] = R[i] = inputAmp * std::sin(2.0 * 3.14159265358979323846 * freqHz * i / (sr * factor));
            core.processBlock(L.data(), R.data(), N, p);
            float outPeak = 0.0f;
            for (int i = measStart; i < N; ++i) outPeak = std::max(outPeak, std::abs(L[i]));
            float outDb = 20.0f * std::log10(std::max(1e-12f, outPeak));
            float measuredRatio = (inputDb - threshDb) / std::max(0.001f, (outDb - threshDb));
            float tol = (freqHz < 100.0f) ? 1.5f : 0.5f;
            std::cout << factor << "x @ " << freqHz << " Hz | 10:1 Measured: " << measuredRatio << ":1\n";
            CHECK(std::abs(measuredRatio - 10.0f) <= tol, "Oversampled 10:1 ratio within tolerance");
        }
    }

    std::cout << "\n=== 15. Meter: 0 dBFS Sine Peak & RMS ===\n";
    {
        dsp::Meter m;
        m.prepare(sr);
        const int N = static_cast<int>(sr * 2.0);
        std::vector<float> s(N);
        for (int i = 0; i < N; ++i)
            s[i] = std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
        m.processBlock(s.data(), s.data(), N);
        std::cout << "0 dBFS sine | Peak: " << m.getPeakDb() << " dB | RMS: " << m.getRmsDb() << " dB\n";
        CHECK(std::abs(m.getPeakDb() - 0.0f) <= 0.05f, "Peak reads 0.0 dB (+/-0.05)");
        CHECK(std::abs(m.getRmsDb() - (-3.01f)) <= 0.1f, "RMS reads -3.01 dB (+/-0.1)");
    }

    std::cout << "\n=== 16. Meter: Peak-Hold & Decay ===\n";
    {
        dsp::Meter m;
        m.prepare(sr, 1.5f, 12.0f); // 1.5 s hold, 12 dB/s decay
        std::vector<float> one(512, 1.0f), zero(512, 0.0f);
        m.processBlock(one.data(), one.data(), 512);
        // Advance 1.5 s (hold) + 0.5 s (decay -> -6.0 dB)
        const int blocks = static_cast<int>((2.0 * sr) / 512.0);
        for (int b = 0; b < blocks; ++b)
            m.processBlock(zero.data(), zero.data(), 512);
        std::cout << "Peak-hold at hold+0.5 s: " << m.getPeakHoldDb() << " dB (expected ~-6.0 dB)\n";
        CHECK(std::abs(m.getPeakHoldDb() - (-6.0f)) <= 0.5f, "Peak-hold decays at 12 dB/s after 1.5 s hold");
    }

    std::cout << "\n=== 17. Meter: Sticky Clip Indicator (+0.1 dBFS) ===\n";
    {
        dsp::BusChain chain;
        chain.prepare(sr, 512);
        dsp::BusChainParams bp;
        bp.osStage = 3; // 8x
        bp.clipperOn = true;
        bp.comp.thresholdDb = 0.0f;

        juce::AudioBuffer<float> buf(2, 512);
        for (int i = 0; i < 512; ++i) {
            float s = 2.0f * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            buf.setSample(0, i, s);
            buf.setSample(1, i, s);
        }
        chain.processBlock(buf, nullptr, nullptr, bp);
        CHECK(!chain.getOutputMeter().hasClipped(), "Clipper ON at 8x (amp 2.0) keeps clip LED OFF");

        bp.clipperOn = false;
        for (int i = 0; i < 512; ++i) {
            float s = 1.5f * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / sr);
            buf.setSample(0, i, s);
            buf.setSample(1, i, s);
        }
        chain.processBlock(buf, nullptr, nullptr, bp);
        CHECK(chain.getOutputMeter().hasClipped(), "Clipper OFF (amp 1.5) latches clip LED");
        chain.resetClipIndicators();
        CHECK(!chain.getOutputMeter().hasClipped(), "Clip LED clears on reset");
    }

    std::cout << "\n=== 18. GR Meter: 2:1 / 4:1 / 10:1 Steady-State ===\n";
    {
        const float expectedGr[] = { 5.0f, 7.5f, 9.0f };
        for (int idx = 0; idx < 3; ++idx) {
            dsp::BusChain chain;
            chain.prepare(sr, 512);
            dsp::BusChainParams bp;
            bp.comp.thresholdDb = -20.0f;
            bp.comp.ratio = ratios[idx];
            bp.comp.attackMs = 10.0f;
            bp.comp.releaseSec = 0.3f;

            juce::AudioBuffer<float> buf(2, 512);
            int sampleIdx = 0;
            for (int b = 0; b < 130; ++b) {
                for (int i = 0; i < 512; ++i) {
                    float v = inputAmp * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * sampleIdx++ / sr);
                    buf.setSample(0, i, v);
                    buf.setSample(1, i, v);
                }
                chain.processBlock(buf, nullptr, nullptr, bp);
            }
            float gr = chain.getGrMeter().getGrDb();
            std::cout << "Ratio " << ratios[idx] << ":1 | GR Meter: " << gr << " dB (expected ~" << expectedGr[idx] << " dB)\n";
            CHECK(std::abs(gr - expectedGr[idx]) <= 1.0f, "GR meter within +/-1 dB");
        }
    }

    std::cout << "\n=== 19. Meter: Two-Thread Lock-Free Safety (1M Reads) ===\n";
    {
        dsp::Meter m;
        m.prepare(sr);
        std::atomic<bool> done { false };
        std::thread writer([&]() {
            float buf[128];
            for (int i = 0; i < 128; ++i) buf[i] = 0.5f * std::sin(0.1f * i);
            while (!done.load(std::memory_order_relaxed))
                m.processBlock(buf, buf, 128);
        });

        bool anyBad = false;
        for (int i = 0; i < 1000000; ++i) {
            float p = m.getPeakDb();
            float r = m.getRmsDb();
            float h = m.getPeakHoldDb();
            if (std::isnan(p) || std::isnan(r) || std::isnan(h) ||
                p < dsp::Meter::kMinDb || p > dsp::Meter::kMaxDb) {
                anyBad = true;
                break;
            }
        }
        done.store(true, std::memory_order_relaxed);
        writer.join();
        CHECK(!anyBad, "1M concurrent meter reads without NaN or out-of-range values");
    }

    std::cout << "\n=== 20. TripleBuffer: 1M Snapshots Lock-Free & Monotonic ===\n";
    {
        struct SeqSnap { uint64_t seq = 0; uint64_t check = 0; };
        dsp::TripleBuffer<SeqSnap> tb;
        std::atomic<bool> done { false };
        std::thread writer([&]() {
            for (uint64_t s = 1; s <= 1000000; ++s) {
                auto& w = tb.getWriteBuffer();
                w.seq = s;
                w.check = s * 0x9E3779B97F4A7C15ULL;
                tb.publish();
            }
            done.store(true, std::memory_order_release);
        });
        bool torn = false, backwards = false;
        uint64_t lastSeq = 0;
        while (!done.load(std::memory_order_acquire)) {
            const auto& r = tb.acquire();
            if (r.check != r.seq * 0x9E3779B97F4A7C15ULL) { torn = true; break; }
            if (r.seq < lastSeq) { backwards = true; break; }
            lastSeq = r.seq;
        }
        writer.join();
        CHECK(!torn && !backwards, "1M TripleBuffer snapshots: zero tearing, monotonic seq");
    }

    std::cout << "\n=== 21. Shape mode + Quiet control, end to end (1x and 4x) ===\n";
    newenv::shapeAndQuiet();

    std::cout << "\n=== 22. Envelope controller, minimum gap, 64-point limit, state round trip ===\n";
    newenv::controllerAndState();

    std::cout << "\nTotal failures: " << gFailures << "\n";
    return (gFailures == 0) ? 0 : 1;
}
