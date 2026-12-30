# Stage 6 primary analysis (29.12.2026, 2209-A): cumulative link mixed model (ordinal::clmm).
# Ordinal outcome (1-4) ~ method + forest density + cut time, scenario as random effect.
# Usage: Rscript evaluation_clmm.R <results.csv> <output.csv>
suppressMessages(library(ordinal))
a <- commandArgs(TRUE)
d <- read.csv(a[1])
d$b <- droplevels(factor(d$level, levels = 1:4, ordered = TRUE))
d$density <- factor(d$density); d$cut <- factor(d$cut); d$scenario <- factor(d$scenario)
result <- NULL
for (ref in c("conservative", "rule")) {
  if (!(ref %in% d$method) || length(unique(d$method)) < 2) next
  d$method <- relevel(factor(d$method), ref = ref)
  # A factor with a single level cannot enter the model (series half done, or a single forest density)
  fixed <- c("method", Filter(function(v) nlevels(d[[v]]) > 1, c("density", "cut")))
  f <- as.formula(paste("b ~", paste(fixed, collapse = " + "), "+ (1 | scenario)"))
  m <- tryCatch(clmm(f, data = d, Hess = TRUE, nAGQ = 10),
                error = function(e) { message("clmm error: ", conditionMessage(e)); NULL })
  if (is.null(m)) next
  s <- summary(m)$coefficients
  s <- s[grepl("^method", rownames(s)), , drop = FALSE]
  result <- rbind(result, data.frame(reference = ref, term = sub("^method", "", rownames(s)),
                                     log_odds = s[, 1], se = s[, 2], z = s[, 3], p = s[, 4],
                                     odds_ratio = exp(s[, 1]), lower95 = exp(s[, 1] - 1.96 * s[, 2]),
                                     upper95 = exp(s[, 1] + 1.96 * s[, 2]),
                                     scenario_sd = attr(VarCorr(m)$scenario, "stddev"), logLik = as.numeric(logLik(m))))
}
if (is.null(result)) result <- data.frame(reference = character(), term = character(), log_odds = numeric(),
                                          se = numeric(), z = numeric(), p = numeric(), odds_ratio = numeric(),
                                          lower95 = numeric(), upper95 = numeric(), scenario_sd = numeric(),
                                          logLik = numeric())
write.csv(result, a[2], row.names = FALSE)
print(result)
