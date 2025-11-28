std_msgs/Header header  # 标准头信息（时间戳+坐标系）
string robot_id         # 机器人ID（如"red_1"）
float64 x
float64 y
bool isalive
int32 blood
int32 bullets
int32 type #1=己方机器人，2=敌方自动机器人，3=敌方守卫