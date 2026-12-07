# decide.py - 纯逻辑：把"一次识别结果"变成"该不该发串口、发什么"
# 不依赖 maix，可以在电脑上用普通 python 跑单元测试。
#
# 模型之外提升准确度的三件事都在这里：
#   1) 拒识：置信度太低的帧直接当没看见，不投票
#   2) 迟滞 + 最小驻留：改结果要连续够票，且候选必须活过 DIGIT_MIN_DWELL 秒
#   3) 多视角一致性：整帧/裁剪两路结果不一致时降权，两路一致才算强证据

VOTE_N = 5            # 投票窗口
VOTE_KEEP = 3         # 至少几票
DIGIT_MIN_PROB = 0.65  # 加权平均置信度下限
REJECT_PROB = 0.55     # 低于这个直接拒识，连投票都不进
DISAGREE_SCALE = 0.5   # 两路不一致时该票的权重
MIN_VOTES_AGREE = 2    # 至少要几票是"两路一致"的
DIGIT_MIN_DWELL = 0.5  # 新结果必须存活这么久才允许替换旧结果（秒）

LIGHT_MIN_AREA = 800
LIGHT_STABLE_N = 5     # 换色要连续这么多帧一致
LIGHT_NONE_N = 20      # 判灭要连续这么多帧


class Decider:
    def __init__(self):
        self.hist = []          # [(label, weight, agree)]
        self.digit = None       # 已经发出去的稳定值
        self.pending = None     # (label, since_ts)
        self.light = None
        self.light_cand = None
        self.light_n = 0
        self.rejected = 0       # 被拒识的帧数，方便看阈值是否过严

    # ---------- 数字 ----------
    def feed_digit(self, label, prob, agree, now):
        """返回要发的 [(code, desc)]，没变化就返回空列表。"""
        if not label:
            return []
        prob = float(prob)
        if prob < REJECT_PROB:
            self.rejected += 1
            return []
        weight = prob if agree else prob * DISAGREE_SCALE
        self.hist.append((label, weight, bool(agree)))
        del self.hist[:-VOTE_N]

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

        # 迟滞：新结果必须先"活"够 DIGIT_MIN_DWELL 秒
        if self.pending is None or self.pending[0] != best:
            self.pending = (best, now)
            return []
        if now - self.pending[1] < DIGIT_MIN_DWELL:
            return []

        self.digit = best
        self.pending = None
        # 返回值只表示"结论变了"，真正发什么字节由 serial6 决定
        return [(str(best), "digit %s avg %.2f" % (best, avg))]

    # ---------- 红绿灯 ----------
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
