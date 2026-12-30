import rclpy, torch, control, gymnasium as gym
from stable_baselines3 import PPO
from torch.utils.tensorboard import SummaryWriter
torch.set_num_threads(2)
env=gym.make("CartPole-v1")
model=PPO("MlpPolicy",env,n_steps=64,batch_size=32,n_epochs=2,device="cpu",seed=2,tensorboard_log="log/training")
model.learn(128)
print("PPO steps",model.num_timesteps,torch.__version__,"LQR",control.lqr([[0,1],[1,0]],[[0],[1]],[[1,0],[0,1]],[[1]])[0])
env.close()
