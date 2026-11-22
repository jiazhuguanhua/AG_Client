# seq == 0 indicates no receipt; processed is false for locally published intents.
string task_id
uint64 seq
string op
float64 sent_at
float64 received_at
bool processed
bool accepted
string reason
string qr_id
