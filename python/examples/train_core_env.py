"""Train a hover policy with PPO on the in-process C++ core (no Godot, no server).

    # from the repo root:
    pip install -e python[rl]
    g++ -std=c++20 -O3 -shared -fPIC -Iinclude -Iweb/core \
        web/core/drone_core.cpp web/core/capi.cpp -o libskysim_core.so
    cd python && python examples/train_core_env.py --lib ../libskysim_core.so
    g++ -std=c++20 -O3 -shared -fPIC -Iinclude -Iweb/core \
        web/core/drone_core.cpp web/core/capi.cpp -o libskysim_core.so
    python examples/train_core_env.py --lib libskysim_core.so --timesteps 50000
"""
import argparse
import os
import sys
import time

BUILD_CMD = ("g++ -std=c++20 -O3 -shared -fPIC -Iinclude -Iweb/core "
             "web/core/drone_core.cpp web/core/capi.cpp -o libskysim_core.so")
EPISODES = 10


def evaluate(env, policy, seeds):
    """Run one episode per seed; return mean reward, mean final distance, steps/sec."""
    rewards, dists, steps = [], [], 0
    t0 = time.perf_counter()
    for seed in seeds:
        obs, _ = env.reset(seed=seed)
        done, total, info = False, 0.0, {}
        while not done:
            action = policy(obs)
            obs, reward, terminated, truncated, info = env.step(action)
            total += reward
            steps += 1
            done = terminated or truncated
        rewards.append(total)
        dists.append(info["pos_err"])
    elapsed = time.perf_counter() - t0
    n = len(seeds)
    return sum(rewards) / n, sum(dists) / n, steps / elapsed


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lib", default=os.environ.get("SKYSIM_CORE_LIB"),
                    help="path to the compiled core library (default: $SKYSIM_CORE_LIB)")
    ap.add_argument("--timesteps", type=int, default=200_000)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="ppo_core_hover.zip")
    args = ap.parse_args()

    if not args.lib or not os.path.isfile(args.lib):
        raise SystemExit(f"Core library not found ({args.lib or 'no --lib, SKYSIM_CORE_LIB unset'}). "
                         f"Build it with: {BUILD_CMD}")

    try:
        from stable_baselines3 import PPO
        from stable_baselines3.common.env_checker import check_env
    except ImportError:
        raise SystemExit("Install RL extras: pip install -e python[rl]")

    from skysim.core_env import SkySimCoreHoverEnv

    env = SkySimCoreHoverEnv(lib_path=args.lib)
    check_env(env, warn=True)   # validates the Gym interface

    model = PPO("MlpPolicy", env, seed=args.seed, verbose=1)
    model.learn(total_timesteps=args.timesteps)
    model.save(args.out)
    print("saved:", args.out)

    seeds = range(args.seed, args.seed + EPISODES)
    env.action_space.seed(args.seed)

    def random_policy(_obs):
        return env.action_space.sample()

    def trained_policy(obs):
        action, _ = model.predict(obs, deterministic=True)
        return action

    ppo_r, ppo_d, ppo_sps = evaluate(env, trained_policy, seeds)
    rnd_r, rnd_d, rnd_sps = evaluate(env, random_policy, seeds)
    env.close()

    print(f"\nEvaluation over {EPISODES} seeded episodes each:")
    print(f"{'policy':<10} {'mean reward':>12} {'mean final dist (m)':>20} {'steps/sec':>12}")
    print(f"{'trained':<10} {ppo_r:>12.3f} {ppo_d:>20.3f} {ppo_sps:>12.0f}")
    print(f"{'random':<10} {rnd_r:>12.3f} {rnd_d:>20.3f} {rnd_sps:>12.0f}")
    verdict = "beats" if ppo_r > rnd_r else "does NOT beat"
    print(f"trained policy {verdict} random policy on mean reward")


if __name__ == "__main__":
    sys.exit(main())
