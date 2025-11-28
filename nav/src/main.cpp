//
// Created by sfx233 on 2025/10/7.
//
#include<behaviortree_cpp_v3/bt_factory.h>
int main(int argc, char** argv)
{
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<NavigateToPose>("NavigateToPose");
    factory.registerNodeType<ApproachObject>("ApproachObject");
    factory.registerNodeType<ShootObject>("ShootObject");
    factory.registerNodeType<FindObject>("FindObject");
    factory.registerNodeType<RotateToFace>("RotateToFace");
    factory.registerNodeType<MoveToPosition>("MoveToPosition");
    factory.registerNodeType<RotateToAngle>("RotateToAngle");
    factory.registerNodeType<Wait>("Wait");
    factory.registerNodeType<PrintMessage>("PrintMessage");
    factory.registerNodeType<SetBlackboard>("SetBlackboard");
    factory.registerNodeType<GetBlackboard>("GetBlackboard");
    factory.registerNodeType<IsBlackboardValueSet>("IsBlackboardValueSet");
    factory.registerNodeType<ClearBlackboard>("ClearBlackboard");
    factory.registerNodeType<SetBlackboardValue>("SetBlackboardValue");
    factory.registerNodeType<GetBlackboardValue>("GetBlackboardValue");
}