# Diagnostic only. Never authorizes motion or extends the target lease.
std_msgs/Header header
bool real_control
# Exact stamp of the active target whose lease ran out (zero otherwise).
int64 expired_target_ns
# Exact stamp of the most recent accepted explicit stop, while holding.
int64 stop_ns
# Three consecutive stationary command samples with small measured residual.
bool settled
