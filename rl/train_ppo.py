from stable_baselines3 import PPO
from rover_env import RoverGazeboEnv

def main():
    env = RoverGazeboEnv(goal_xy=(3.0, 2.0), use_lidar=False)

    model = PPO(
        policy='MlpPolicy',
        env=env,
        learning_rate=3e-4,
        n_steps=256,
        batch_size=64,
        gamma=0.99,
        verbose=1,
        tensorboard_log='./ppo_rover_logs/',
    )

    print('Starting PPO training...')
    model.learn(total_timesteps=10_000)
    model.save('ppo_adaptive_rover')
    print('Model saved to ppo_adaptive_rover.zip')

    env.close()

if __name__ == '__main__':
    main()
