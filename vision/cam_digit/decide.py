# decide.py - 把一次识别结果变成"该不该发、发什么"
# 不依赖 maix，电脑上能直接跑单测。
# 现场调试嫌太严就加 RELAX=1 启动：门槛整体放松，先看能不能出数，再谈稳不稳。
import os

VOTE_N = 5
VOTE_KEEP = 3
DIGIT_MIN_PROB = 0.65
REJECT_PROB = 0.55
DISAGREE_SCALE = 0.5
MIN_VOTES_AGREE = 2
DIGIT_MIN_DWELL = 0.5

if os.environ.get("RELAX", "0") == "1":
    VOTE_KEEP = 2
    DIGIT_MIN_PROB = 0.50
    REJECT_PROB = 0.40
    MIN_VOTES_AGREE = 1
    DIGIT_MIN_DWELL = 0.2

LIGHT_MIN_AREA = 800
LIGHT_STABLE_N = 5
LIGHT_NONE_N = 20

class Decider:
    def __init__(self):
        self.hist = []
        self.digit = None
        self.pending = None
        self.light = None
        self.light_cand = None
        self.light_n = 0
        self.rejected = 0

    def feed_digit(self, label, prob, agree, now):
        # 低置信度直接丢，不进投票
        if not label:
            return []
        prob = float(prob)
        if prob < REJECT_PROB:
            self.rejected += 1
            return []
        weight = prob if agree else prob * DISAGREE_SCALE
        self.hist.append((label, weight, bool(agree)))
        self.hist = self.hist[-VOTE_N:]

        votes = {}
        agree_cnt = {}
        for lab, w, ag in self.hist:
            votes[lab] = votes.get(lab, 0.0) + w
            if ag:
                agree_cnt[lab] = agree_cnt.get(lab, 0) + 1
        if not votes:
            return []

        best = max(votes, key=votes.get)
        cnt = sum(1 for lab, _, _ in self.hist if lab == best)
        avg = votes[best] / cnt if cnt else 0.0

        if cnt < VOTE_KEEP or avg < DIGIT_MIN_PROB or agree_cnt.get(best, 0) < MIN_VOTES_AGREE:
            return []
        if best == self.digit:
            self.pending = None
            return []

        # 迟滞：新结果要活够 DIGIT_MIN_DWELL 秒才许替换
        if self.pending is None or self.pending[0] != best:
            self.pending = (best, now)
            return []
        if now - self.pending[1] < DIGIT_MIN_DWELL:
            return []

        self.digit = best
        self.pending = None
        return [(str(best), "digit %s avg %.2f" % (best, avg))]

    def feed_light(self, light, area, now):
        if light and (area or 0) < LIGHT_MIN_AREA:
            light = None
        if light == self.light_cand:
            self.light_n += 1
        else:
            self.light_cand = light
            self.light_n = 1
        need = LIGHT_STABLE_N if light else LIGHT_NONE_N
        if self.light_n >= need and light != self.light:
            self.light = light
            return [(light or "NONE", "light %s" % (light or "NONE"))]
        return []
