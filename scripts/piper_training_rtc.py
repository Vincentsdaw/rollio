"""Training-time RTC for OpenPI Pi0.5. Only enabled in the trained branch process."""

import flax.linen as nn
import jax
import jax.numpy as jnp
from openpi.models import gemma, model, pi0
from openpi.shared import array_typing as at

MAX_DELAY = 20


class TokenRMSNorm(gemma.RMSNorm):
    """Keep the checkpoint's Dense_0, projecting just two times per example."""

    @nn.compact
    def __call__(self, x, cond):
        if not isinstance(cond, tuple):
            return super().__call__(x, cond)
        times, locked = cond  # [B, 2, D], [B, H]
        modulation = nn.Dense(x.shape[-1] * 3, kernel_init=nn.initializers.zeros, dtype=x.dtype)(times)
        per_token = jnp.where(locked[..., None], modulation[:, :1], modulation[:, 1:])
        scale, shift, gate = jnp.split(per_token, 3, axis=-1)
        var = jnp.mean(jnp.square(x.astype(jnp.float32)), axis=-1, keepdims=True)
        norm = x * jnp.reciprocal(jnp.sqrt(var + 1e-6))
        return (norm * (1 + scale) + shift).astype(x.dtype), gate


def install_training_rtc():
    # Flax uses explicit module names in Gemma. No parameters are added or renamed.
    gemma.RMSNorm = TokenRMSNorm
    pi0.Pi0.compute_loss = compute_loss


def token_condition(policy, observation, x, time, locked):
    tokens, mask, ar, noisy = policy.embed_suffix(observation, x, time)
    _, _, _, clean = policy.embed_suffix(observation, x, jnp.zeros_like(time))
    return tokens, mask, ar, (jnp.stack([clean, noisy], axis=1), locked)


def conditioned_llm(policy, *args, **kwargs):
    # Upstream annotates cond as a single [B,D] tensor. The two conditions and
    # selection mask are broadcast together through Flax scan in this branch.
    with at.disable_typechecking():
        return policy.PaliGemma.llm(*args, **kwargs)


def sample_delays(key, batch):
    return jax.random.randint(key, (batch,), 0, MAX_DELAY + 1)


def masked_loss(error, locked):
    mse = jnp.mean(jnp.square(error), axis=-1)
    # OpenPI averages the result over B*H. Give each example the same weight.
    return jnp.where(locked, 0.0, mse) * (mse.shape[1] / jnp.sum(~locked, axis=1, keepdims=True))


def compute_loss(self, rng, observation, actions, *, train=False):
    if not self.pi05 or self.action_horizon != 50:
        raise ValueError("Trained RTC requires Pi0.5 H50")
    preprocess_rng, noise_rng, time_rng = jax.random.split(rng, 3)
    observation = model.preprocess_observation(preprocess_rng, observation, train=train)
    batch, horizon, _ = actions.shape
    noise = jax.random.normal(noise_rng, actions.shape)
    time = jax.random.beta(time_rng, 1.5, 1, (batch,)) * 0.999 + 0.001
    delays = sample_delays(jax.random.fold_in(rng, 42), batch)
    locked = jnp.arange(horizon)[None, :] < delays[:, None]
    t = jnp.where(locked, 0.0, time[:, None])[..., None]
    x = t * noise + (1 - t) * actions
    prefix, prefix_mask, prefix_ar = self.embed_prefix(observation)
    suffix, suffix_mask, suffix_ar, cond = token_condition(self, observation, x, time, locked)
    mask = jnp.concatenate([prefix_mask, suffix_mask], axis=1)
    ar = jnp.concatenate([prefix_ar, suffix_ar])
    (_, out), _ = conditioned_llm(
        self, [prefix, suffix], mask=pi0.make_attn_mask(mask, ar),
        positions=jnp.cumsum(mask, axis=1) - 1, adarms_cond=[None, cond],
    )
    return masked_loss(self.action_out_proj(out[:, -horizon:]) - (noise - actions), locked)


def trained_sample(velocity, noise, target, delay, num_steps):
    """Condition every Euler evaluation on the same normalized, clean prefix."""
    locked = jnp.arange(target.shape[1])[None, :, None] < delay

    def step(index, actions):
        flow = velocity(actions, 1.0 - index / num_steps)
        return jnp.where(locked, target, actions - flow / num_steps)

    return jax.lax.fori_loop(0, num_steps, step, jnp.where(locked, target, noise))
