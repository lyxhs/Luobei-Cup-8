# decide.py —— 决定"这一帧该不该发、发什么"
# 不碰硬件，电脑上就能跑单测（tests/test_decide.py）。
# 现场嫌门槛太严可以加 RELAX=1 启动：整体放松，先确认能出数，再回头谈稳不稳。
import os

VOTE_N = 5              # 投票窗口：看最近 5 次
VOTE_KEEP = 3           # 5 次里至少 3 次占同一个数才算数
DIGIT_MIN_PROB = 0.65   # 投票后平均置信度门槛
REJECT_PROB = 0.55      # 单帧低于这个直接丢，不进投票
DISAGREE_SCALE = 0.5    # 多视角意见不一致时这张票打折
MIN_VOTES_AGREE = 2     # 至少 2 票来自"多视角都同意"的帧
DIGIT_MIN_DWELL = 0.5   # 新数字要稳定 0.5 秒才允许替换旧数字

if os.environ.get("RELAX", "0") == "1":
    VOTE_KEEP = 2
    DIGIT_MIN_PROB = 0.50
    REJECT_PROB = 0.40
    MIN_VOTES_AGREE = 1
    DIGIT_MIN_DWELL = 0.2

LIGHT_MIN_AREA = 800    # 灯太小当没看见（防止远处杂光）
LIGHT_STABLE_N = 5      # 连续 5 帧同一颜色才算换灯
LIGHT_NONE_N = 20       # 连续 20 帧没灯才算"没灯"，避免闪烁时来回跳


class Decider:
    def __init__(self):
        self.hist = []          # [(数字, 权重, 是否多视角一致)]
        self.digit = None       # 当前认定的数字
        self.pending = None     # (候选数字, 起始时间)，迟滞用
        self.light = None
        self.light_cand = None
        self.light_n = 0
        self.rejected = 0

    def feed_digit(self, label, prob, agree, now):
        # 没认出 / 置信度太低，直接扔，不污染投票窗口
        if not label:
            return []
        prob = float(prob)
        if prob < REJECT_PROB:
            self.rejected += 1
            return []

        # 多视角打架的帧算半票：它可能有信息量，但不该和一致的帧同权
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

        # 迟滞：新结果得先活够 DIGIT_MIN_DWELL 才许替换，
        # 不然在"1 和 2 之间来回跳"的时候串口会疯掉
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
