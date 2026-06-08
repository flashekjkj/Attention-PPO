#! /home/zx567/Learning/pytorch_env/bin/python3

# 路径相关设置
import sys
import rospkg
rospack = rospkg.RosPack()
package_path = rospack.get_path('zxcar_rl')
sys.path.insert(0,package_path + "/scripts/ppo")
sys.path.insert(0,package_path + "/scripts")

model_path = package_path+"/scripts/ppo/model/"
runs_path = package_path+"/scripts/ppo/runs/"

# 导入 Sparrow_V3 环境包
from utils import str2bool
import utils

# 导入其他功能包
from datetime import datetime
from ppo_att import PPO_agent
import os, shutil
import argparse
import torch

from ppo_gazebo_env import GZ_RL_ENV

parser = argparse.ArgumentParser()

'''PPO 算法 相关配置'''
parser.add_argument('--dvc', type=str, default='cuda', help='网络计算设备')
parser.add_argument('--write', type=str2bool, default=False, help='是否用tensorboard记录训练过程')
parser.add_argument('--Loadmodel', type=str2bool, default=False, help='是否载入模型')
parser.add_argument('--ModelIdex', type=int, default=1000, help='载入哪一个模型(模型文件名称最后的表示训练回合数的整数值),必须指定')
parser.add_argument('--ModelName', type=str, default='model', help='模型文件夹名称，必须指定')
parser.add_argument('--ModelTime', type=str, default='2000-12-28_00_00', help='模型文件夹的时间后缀，必须指定')


parser.add_argument('--seed', type=int, default=0, help='随机数种子')
parser.add_argument('--Max_train_eps', type=int, default=int(5000), help='最大训练回合数')
parser.add_argument('--Max_train_time', type=int, default=int(30), help='最大训练分钟数')
parser.add_argument('--end_mode', type=str2bool, default=True, help='按照最大训练时间来结束还是按照最大回合数来结束训练,true:回合数, false:时间')
parser.add_argument('--save_interval', type=int, default=int(200), help='多少回合保存一次模型')


parser.add_argument('--gamma', type=float, default=0.99, help='agent的gamma参数')
parser.add_argument('--net_width', type=int, default=256, help='网络隐藏层宽度')
parser.add_argument('--net_depth', type=int, default=2, help='网络隐藏层深度,默认隐藏层深度为1')
parser.add_argument('--lr_critic', type=float, default=0.001, help='Critic网络学习率')
parser.add_argument('--lr_actor', type=float, default=0.001, help='Actor网络学习率')


parser.add_argument('--batch_size', type=int, default=64, help='每次经验回放更新critic网络时,采样的个数')
parser.add_argument('--train_exp_num', type=int, default=1024, help='经验回放区的大小')
parser.add_argument('--lambd', type=float, default=0.95, help='用于GAE计算')
parser.add_argument('--adv_normalization', type=str2bool, default=False, help='adv优势函数是否归一化')
parser.add_argument('--entropy_init', type=float, default=0.2, help='熵正则项系数的初始值')
parser.add_argument('--entropy_min', type=float, default=0.00001, help='熵正则项系数的最小值')
parser.add_argument('--entropy_decay', type=float, default=0.98, help='熵正则项系数衰减率')
parser.add_argument('--clip_rate', type=float, default=0.2, help='PPO 裁减率')
parser.add_argument('--K_epochs', type=int, default=10, help='每次train,训练的次数')
parser.add_argument('--l2_reg', type=float, default=0, help='critic网络权重参数的正则化')


parser.add_argument('--car_name', type=str, default='car1', help='要训练的小车名称')


opt = parser.parse_args()
opt.dvc = torch.device(opt.dvc) # from str to torch.device
print("ppo_train_gazebo.py 运行参数: ")
print(opt)
print("===========================================================================")


# 创建一个包装类来增强 PPO_agent 的 train 方法
class EnhancedPPOAgent(PPO_agent):
    def __init__(self, timenow, model_name, **kwargs):
        super().__init__(timenow, model_name, **kwargs)
        # 用于存储训练过程中的损失值
        self.last_train_losses = {
            'actor_loss': 0.0,
            'critic_loss': 0.0,
            'entropy': 0.0
        }
    
    def train(self):
        """重写train方法，返回损失值"""
        if self.entropy_coef <= self.entropy_min:
            self.entropy_coef = self.entropy_min

        # 熵系数衰减(探索率衰减)
        self.entropy_coef *= self.entropy_decay
        print(f"开始训练agent...")
        
        # 从hoder中取出值
        s = self.s_hoder
        a = self.a_hoder
        r = self.r_hoder
        s_next = self.s_next_hoder
        old_prob_a = self.prob_a_hoder
        done = self.done_hoder
        dw = self.dw_hoder

        # 计算GAE 优势函数
        with torch.no_grad():
            vs = self.critic(s)
            vs_ = self.critic(s_next)

            # dw 了的经验不加vs_
            deltas = r + self.gamma * vs_ * (~dw) - vs
            deltas = deltas.cpu().flatten().numpy()
            adv = [0]

            # 计算GAE
            for dlt, done_item in zip(deltas[::-1], done.cpu().flatten().numpy()[::-1]):
                advantage = dlt + self.gamma * self.lambd * adv[-1] * (~done_item)
                adv.append(advantage)
            adv.reverse()
            adv = copy.deepcopy(adv[0:-1])
            adv = torch.tensor(adv).unsqueeze(1).float().to(self.dvc)
            td_target = adv + vs
            if self.adv_normalization:
                adv = (adv - adv.mean()) / ((adv.std() + 1e-4))

        # 更新网络
        optim_iter_num = int(math.ceil(s.shape[0] / self.batch_size))
        
        # 累积损失值
        total_actor_loss = 0.0
        total_critic_loss = 0.0
        total_entropy = 0.0
        num_updates = 0

        for epoch in range(self.K_epochs):
            # Shuffle the trajectory
            perm = np.arange(s.shape[0])
            np.random.shuffle(perm)
            perm = torch.LongTensor(perm).to(self.dvc)
            # 取出打乱顺序后的样本
            s_shuffled = s[perm].clone()
            a_shuffled = a[perm].clone()
            td_target_shuffled = td_target[perm].clone()
            adv_shuffled = adv[perm].clone()
            old_prob_a_shuffled = old_prob_a[perm].clone()

            # mini-batch ppo更新
            for i in range(optim_iter_num):
                index = slice(i * self.batch_size, min((i + 1) * self.batch_size, s.shape[0]))
                
                # 更新actor网络
                prob = self.actor(s_shuffled[index])
                entropy = Categorical(prob).entropy().mean()
                prob_a = prob.gather(1, a_shuffled[index])
                ratio = torch.exp(torch.log(prob_a) - torch.log(old_prob_a_shuffled[index]))

                surr1 = ratio * adv_shuffled[index]
                surr2 = torch.clamp(ratio, 1 - self.clip_rate, 1 + self.clip_rate) * adv_shuffled[index]
                a_loss = -torch.min(surr1, surr2) - self.entropy_coef * entropy

                self.actor_optimizer.zero_grad()
                a_loss.mean().backward()
                torch.nn.utils.clip_grad_norm_(self.actor.parameters(), 40)
                self.actor_optimizer.step()

                # 更新critic网络
                c_loss = (self.critic(s_shuffled[index]) - td_target_shuffled[index]).pow(2).mean()
                for name, param in self.critic.named_parameters():
                    if 'weight' in name:
                        c_loss += param.pow(2).sum() * self.l2_reg

                self.critic_optimizer.zero_grad()
                c_loss.backward()
                self.critic_optimizer.step()
                
                # 累积损失
                total_actor_loss += a_loss.mean().item()
                total_critic_loss += c_loss.item()
                total_entropy += entropy.item()
                num_updates += 1
        
        # 计算平均损失
        if num_updates > 0:
            self.last_train_losses['actor_loss'] = total_actor_loss / num_updates
            self.last_train_losses['critic_loss'] = total_critic_loss / num_updates
            self.last_train_losses['entropy'] = total_entropy / num_updates
        
        return self.last_train_losses


def main():
    env = GZ_RL_ENV(opt.car_name)               # 创建同Gazebo环境交互的ros虚拟环境 GZ_RL_ENV
    opt.state_dim = env.state_dim           # opt的状态维数设置,以传递给agent
    opt.action_dim = env.action_dim         # opt的动作维度设置,以传递给agent
    MaxEpisodes = opt.Max_train_eps         # 保存最大的训练回合数
    MaxMinute = opt.Max_train_time          # 保存最大的训练时间
    algo_name = 'ppo'                       # 设置算法名称,用于保存模型和保存日志
    model_name = opt.ModelName              # 设置模型名称,用于保存模型和保存日志以及载入模型
    model_time = opt.ModelTime              # 设置模型时间后缀,用于载入模型
    model_idex = opt.ModelIdex              # 设置模型idex,用于载入模型

    # Seed Everything  设置随机种子和PyTorch的相关配置，以保证实验的可复现性。
    torch.manual_seed(opt.seed)  # 设置CPU上PyTorch的随机种子
    torch.cuda.manual_seed(opt.seed)  # 设置GPU上PyTorch的随机种子
    torch.backends.cudnn.deterministic = True  # 让cudnn的卷积算法确定性，保证每次结果一致
    torch.backends.cudnn.benchmark = False  # 禁用cudnn的自动优化，进一步保证结果可复现

    print(f"Car: {opt.car_name}, Env: {env.name}, Model: {model_name}, state_dim: {opt.state_dim}, action_dim: {opt.action_dim}, \
            Seed: {opt.seed}, max_eps: {MaxEpisodes}, max_time: {MaxMinute}, end_mode: {opt.end_mode}")

    print("===========================================================================")

    # 利用tensorboard对数据进行可视化，此处对tensorboard进行初始化， tensorboard日志文件在runs文件夹下
    # 使用 tensorboard --logdir=... 查看日志文件
    time_start = str()
    time_start = str(datetime.now())[0:-10]
    time_start = time_start[0:13] + '_' + time_start[-2::]
    time_start = time_start.replace(' ', '_')
    if opt.write:
        from torch.utils.tensorboard import SummaryWriter
        writepath = runs_path + 'train--{}--S{}--{}--{}'.format(algo_name,opt.seed,opt.ModelName,time_start)
        if os.path.exists(writepath): 
            shutil.rmtree(writepath)
        writer = SummaryWriter(log_dir=writepath)


    # 创建增强版的agent模型
    agent = EnhancedPPOAgent(time_start, model_name, **vars(opt))          
    # 若选择了加载模型，则agent通过本地模型载入
    if opt.Loadmodel:   
        agent.load(model_name, model_time, algo_name, model_idex)


    # 初始化
    total_episode = 0                                       # 当前总的回合数
    s, info = env.reset()                                   # 重置环境，获取初始的状态,s是numpy数组
    eps_r = 0                                               # 回合总奖励
    eps_step = 0                                            # 回合步数
    exp_num = 0                                             # 经验数量
    train_time = 0                                          # 训练次数
    time_now = datetime.now()
    time_has = utils.getRunTime(time_start, time_now)
    
    # 成功率统计相关变量
    success_window = 100                                    # 滑动窗口大小
    recent_successes = []                                   # 存储最近的成功记录
    
    # 用于记录每回合是否成功
    episode_success = False
    
    while (opt.end_mode and total_episode < MaxEpisodes) or (not opt.end_mode and time_has[1] < MaxMinute):
        done = False                                # 是否有机器人的回合结束了
        episode_success = False                     # 重置当前回合成功标志
        
        # 回合开始前，停止一步，获得初始状态
        a_init = 7             
        s, _1, _2, _3, _4 = env.step(a_init)
        # 与环境交互
        while not done:
            # 选择动作
            a, pi_a = agent.select_action(s)            # 得出的a 和 pi_a 都是tensor数据类型,代表每个机器人的动作和pi_a
            # 在环境中采取策略给出的动作, 返回下一状态s_next,立即奖励r,done,truncated和其他信息  
            s_, r, dw, tr, info = env.step(a)
            # 是否done掉
            done = (dw | tr)
            
            # 检查是否成功到达目标点
            # 根据环境信息判断：到达目标点时 isReach 为 True，奖励为 AWARD(500)
            if info.get('reach', False) or r == env.AWARD:
                episode_success = True
            
            # 存储单步经验到agent
            agent.put_data(s, a, r, s_, pi_a, done, dw, exp_idx=exp_num % opt.train_exp_num)
            # 将s 替换为 s_next，以便下一步执行
            s = s_
            # 累加回合奖励和步数
            eps_r += r 
            eps_step += 1
            # 累加经验数
            exp_num += 1
            # 到点就训练一次agent
            if exp_num % opt.train_exp_num == 0:
                s, _1, _2, _3, _4 = env.step(a_init)
                time_now = datetime.now()
                train_time += 1
                print(f"===============================  总经验数量:{exp_num}  开始训练")
                # 获取训练损失
                loss_info = agent.train()
                print(f"===============================  第{train_time}次训练结束")
                print(f"   Actor Loss: {loss_info['actor_loss']:.6f}, Critic Loss: {loss_info['critic_loss']:.6f}, Entropy: {loss_info['entropy']:.6f}")
        
        # 更新成功率统计
        recent_successes.append(1 if episode_success else 0)
        if len(recent_successes) > success_window:
            recent_successes.pop(0)
        success_rate = sum(recent_successes) / len(recent_successes)
        
        time_now = datetime.now()
        time_has = utils.getRunTime(time_start, time_now)
        # 回合数 + 1 
        total_episode += 1
        
        # 日志记录 and 评估模型  
        if opt.write:
            # 记录回合奖励
            writer.add_scalar('ep_r', eps_r, global_step=total_episode if opt.end_mode else time_has[2])
            # 记录成功率
            writer.add_scalar('success_rate', success_rate, global_step=total_episode if opt.end_mode else time_has[2])
            # 记录回合步数
            writer.add_scalar('episode_length', eps_step, global_step=total_episode if opt.end_mode else time_has[2])
            # 记录损失值
            if train_time > 0 and exp_num % opt.train_exp_num == 0:
                writer.add_scalar('loss/actor_loss', loss_info['actor_loss'], total_episode)
                writer.add_scalar('loss/critic_loss', loss_info['critic_loss'], total_episode)
                writer.add_scalar('loss/entropy', loss_info['entropy'], total_episode)
            # 记录熵系数
            writer.add_scalar('params/entropy_coef', agent.entropy_coef, total_episode)
        
        print(
            ' episode:{}'.format(int(total_episode)),
            ' seed:', opt.seed,
            ' success:', '✓' if episode_success else '✗',
            ' success_rate: {:.2f}%'.format(success_rate * 100),
            ' entropy_coef:', round(agent.entropy_coef, 6),
            ' exp_num:', exp_num,
            ' has_time:', time_has[2], 's',
            ' eps_r:', int(eps_r),
            ' eps_step:', eps_step
        )
        print("---------------------------------------------------------------")
        
        # 每10个回合打印一次详细损失信息
        if total_episode % 10 == 0 and train_time > 0 and exp_num % opt.train_exp_num == 0:
            print(f"   [Loss Summary] Actor: {loss_info['actor_loss']:.6f}, Critic: {loss_info['critic_loss']:.6f}, Entropy: {loss_info['entropy']:.6f}")
        
        # 将回合总奖励和步数置0
        eps_r = 0
        eps_step = 0

        # 保存模型
        if total_episode % opt.save_interval == 0 and opt.write == True:
            agent.save(algo_name, int(total_episode))
            print(f"模型已保存，当前成功率: {success_rate*100:.2f}%")


    env.close()         # 关闭sparrow环境
    time_now = datetime.now
    print(f"程序运行结束，总时长: {utils.getRunTime(time_start, time_now)[0]}, 收集到的经验数: {exp_num}, 共训练{train_time}次")
    print(f"最终成功率: {sum(recent_successes)}/{len(recent_successes)} = {sum(recent_successes)/len(recent_successes)*100:.2f}%")


# main函数, 程序入口
if __name__ == '__main__':
    main()