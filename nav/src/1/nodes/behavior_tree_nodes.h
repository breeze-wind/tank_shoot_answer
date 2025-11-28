//
// Created by sfx233 on 2025/9/30.
//

#ifndef MAPPING_BEHAVIOR_TREE_NODES_H
#define MAPPING_BEHAVIOR_TREE_NODES_H

// behavior_tree_nodes.h
#include<behaviortree_cpp_v3>
#include <iostream>
#include <string>

// 条件节点
class HasTwoPasswordFragments : public BT::ConditionNode
{
public:
    HasTwoPasswordFragments(const std::string& name) : BT::ConditionNode(name, {}) {}

    BT::NodeStatus tick() override
    {
        // 从全局状态或黑板获取密码片段数量
        int fragments = getGlobalState().password_fragments;
        if (fragments >= 2) {
            std::cout << "已收集 " << fragments << " 个密码片段" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::FAILURE;
    }
};

class HasCorrectPasswordFromJudge : public BT::ConditionNode
{
public:
    HasCorrectPasswordFromJudge(const std::string& name) : BT::ConditionNode(name, {}) {}

    BT::NodeStatus tick() override
    {
        if (getGlobalState().has_correct_password) {
            std::cout << "已获得判题机正确密码" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::FAILURE;
    }
};

class IsBaseInvincibilityRemoved : public BT::ConditionNode
{
public:
    IsBaseInvincibilityRemoved(const std::string& name) : BT::ConditionNode(name, {}) {}

    BT::NodeStatus tick() override
    {
        if (getGlobalState().base_invincibility_removed) {
            std::cout << "基地无敌已解除" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::FAILURE;
    }
};

class IsHealthSufficient : public BT::ConditionNode
{
public:
    IsHealthSufficient(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts()
    {
        return { BT::InputPort<int>("threshold") };
    }

    BT::NodeStatus tick() override
    {
        auto threshold = getInput<int>("threshold");
        if (!threshold) {
            throw BT::RuntimeError("missing threshold port");
        }

        int health = getGlobalState().health;
        if (health > threshold.value()) {
            std::cout << "血量充足: " << health << "/" << threshold.value() << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::FAILURE;
    }
};

class IsAmmoSufficient : public BT::ConditionNode
{
public:
    IsAmmoSufficient(const std::string& name, const BT::NodeConfig& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts()
    {
        return { BT::InputPort<int>("threshold") };
    }

    BT::NodeStatus tick() override
    {
        auto threshold = getInput<int>("threshold");
        if (!threshold) {
            throw BT::RuntimeError("missing threshold port");
        }

        int ammo = getGlobalState().ammo;
        if (ammo > threshold.value()) {
            std::cout << "弹量充足: " << ammo << "/" << threshold.value() << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::FAILURE;
    }
};

// 动作节点
class NavToEnemyBase : public BT::StatefulActionNode
{
public:
    NavToEnemyBase(const std::string& name, const BT::NodeConfig& config)
        : BT::StatefulActionNode(name, config) {}

    BT::NodeStatus onStart() override
    {
        std::cout << "开始导航到敌方基地..." << std::endl;
        // 调用导航系统
        if (getGlobalState().navigateTo("enemy_base")) {
            return BT::NodeStatus::RUNNING;
        }
        return BT::NodeStatus::FAILURE;
    }

    BT::NodeStatus onRunning() override
    {
        if (getGlobalState().isNavigationComplete()) {
            std::cout << "到达敌方基地" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
        std::cout << "导航到基地被中断" << std::endl;
        getGlobalState().cancelNavigation();
    }
};

class AttackEnemyBase : public BT::StatefulActionNode
{
public:
    AttackEnemyBase(const std::string& name, const BT::NodeConfig& config)
        : BT::StatefulActionNode(name, config) {}

    BT::NodeStatus onStart() override
    {
        std::cout << "开始攻击敌方基地..." << std::endl;
        if (getGlobalState().startAttack("enemy_base")) {
            return BT::NodeStatus::RUNNING;
        }
        return BT::NodeStatus::FAILURE;
    }

    BT::NodeStatus onRunning() override
    {
        if (getGlobalState().isAttackComplete()) {
            std::cout << "基地攻击完成" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
        std::cout << "基地攻击被中断" << std::endl;
        getGlobalState().cancelAttack();
    }
};

// 其他动作节点的类似实现...
class NavToEnemyInfantry : public BT::StatefulActionNode
{
public:
    NavToEnemyInfantry(const std::string& name, const BT::NodeConfig& config)
        : BT::StatefulActionNode(name, config) {}

    BT::NodeStatus onStart() override
    {
        std::cout << "导航到敌方步兵..." << std::endl;
        if (getGlobalState().navigateTo("enemy_infantry")) {
            return BT::NodeStatus::RUNNING;
        }
        return BT::NodeStatus::FAILURE;
    }

    BT::NodeStatus onRunning() override
    {
        if (getGlobalState().isNavigationComplete()) {
            std::cout << "到达敌方步兵位置" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
        getGlobalState().cancelNavigation();
    }
};

class AttackEnemyInfantry : public BT::SyncActionNode
{
public:
    AttackEnemyInfantry(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    BT::NodeStatus tick() override
    {
        std::cout << "攻击敌方步兵..." << std::endl;
        if (getGlobalState().attackInfantry()) {
            // 消耗弹药
            getGlobalState().ammo -= 1;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::FAILURE;
    }
};

class RecordCollectedPassword : public BT::SyncActionNode
{
public:
    RecordCollectedPassword(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    BT::NodeStatus tick() override
    {
        getGlobalState().password_fragments += 1;
        std::cout << "记录密码片段，当前数量: " << getGlobalState().password_fragments << std::endl;
        return BT::NodeStatus::SUCCESS;
    }
};

class NavToSupplyArea : public BT::StatefulActionNode
{
public:
    NavToSupplyArea(const std::string& name, const BT::NodeConfig& config)
        : BT::StatefulActionNode(name, config) {}

    BT::NodeStatus onStart() override
    {
        std::cout << "导航到补给区..." << std::endl;
        if (getGlobalState().navigateTo("supply_area")) {
            return BT::NodeStatus::RUNNING;
        }
        return BT::NodeStatus::FAILURE;
    }

    BT::NodeStatus onRunning() override
    {
        if (getGlobalState().isNavigationComplete()) {
            std::cout << "到达补给区" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
        getGlobalState().cancelNavigation();
    }
};

class PerformSupply : public BT::StatefulActionNode
{
public:
    PerformSupply(const std::string& name, const BT::NodeConfig& config)
        : BT::StatefulActionNode(name, config) {}

    BT::NodeStatus onStart() override
    {
        std::cout << "开始补给..." << std::endl;
        getGlobalState().startSupply();
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
        if (getGlobalState().isSupplyComplete()) {
            // 恢复血量和弹药
            getGlobalState().health = 100;
            getGlobalState().ammo = 30;
            std::cout << "补给完成" << std::endl;
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
        std::cout << "补给被中断" << std::endl;
    }
};

class ForceRetryCollectStage : public BT::SyncActionNode
{
public:
    ForceRetryCollectStage(const std::string& name, const BT::NodeConfig& config)
        : BT::SyncActionNode(name, config) {}

    BT::NodeStatus tick() override
    {
        std::cout << "重新尝试收集阶段..." << std::endl;
        return BT::NodeStatus::SUCCESS;
    }
};

#endif //MAPPING_BEHAVIOR_TREE_NODES_H