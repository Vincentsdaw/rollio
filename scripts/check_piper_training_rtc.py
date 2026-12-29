"""CPU-only checks against the installed OpenPI JAX stack, without robot or network."""

from types import MethodType

import numpy as np

import train_piper_pi05_book_cup as train


def main():
    args = train.parse_args(["train", "--preset", "h50-trained-rtc", "--resume"])
    train.configure_python_paths(args.openpi_root, args.vendor_root)
    import jax
    import jax.numpy as jnp
    from flax import nnx
    from openpi.models import gemma
    from openpi.shared.nnx_utils import module_jit
    import piper_training_rtc as rtc
    import serve_piper_pi05_book_cup as serve
    from scripts import train as upstream
    from openpi.training import sharding

    assert jax.default_backend() == "cpu"
    key = jax.random.key(2)
    assert set(np.asarray(rtc.sample_delays(key, 4096))) == set(range(21))
    locked = jnp.arange(50)[None, :] < jnp.array([0, 20])[:, None]
    ones = jnp.ones((2, 50, 32))
    np.testing.assert_allclose(rtc.masked_loss(ones, locked).mean(axis=1), 1, atol=1e-6)
    grad = jax.grad(lambda x: rtc.masked_loss(x, locked).mean())(ones)
    assert (grad[locked] == 0).all() and (grad[~locked] > 0).all()
    for d in (0, 20):
        def velocity(x, t):
            return jnp.where(jnp.all(x[:, :d] == 1), 2.0, jnp.nan)
        result = rtc.trained_sample(velocity, ones * 0, ones, d, 5)
        np.testing.assert_allclose(result[:, :d], 1)
        np.testing.assert_allclose(result[:, d:], -2)

    original = gemma.RMSNorm()
    x = jax.random.normal(key, (2, 50, 8))
    cond = jax.random.normal(key, (2, 2, 8))
    weights = original.init(key, x, cond[:, 0])
    weights["params"]["Dense_0"]["kernel"] = jax.random.normal(key, (8, 24))
    clean, noisy = [original.apply(weights, x, cond[:, i]) for i in range(2)]
    selected = rtc.TokenRMSNorm().apply(weights, x, (cond, locked))
    for i in range(2):
        np.testing.assert_allclose(selected[i], jnp.where(locked[..., None], clean[i], noisy[i]), atol=1e-5)

    cfg = train.build_config(args)
    assert cfg.save_interval == cfg.keep_period == 5000
    assert cfg.lr_schedule.decay_steps == cfg.num_train_steps == 25000
    mesh = sharding.make_mesh(1)
    def shape():
        return upstream.init_train_state(cfg, key, mesh, resume=True)[0]
    base = shape()
    rtc.install_training_rtc()
    trained = shape()
    for a, b in [(base.params, trained.params), (base.opt_state, trained.opt_state)]:
        assert jax.tree.structure(a) == jax.tree.structure(b)
        assert jax.tree.leaves(a) == jax.tree.leaves(b)
    obs, act = cfg.model.inputs_spec(batch_size=16)
    with sharding.set_mesh(mesh):
        _, metrics = jax.eval_shape(lambda s, o, a: upstream.train_step(cfg, key, s, (o, a)), trained, obs, act)
    assert metrics["loss"].shape == ()
    print("Full 16x50 train_step graph, params and optimizer shape checks passed")
    def sample(state, observation, actions):
        model = nnx.merge(state.model_def, state.params)
        predict = module_jit(MethodType(serve.sample_actions_rtc, model),
                             static_argnames=("hard_lock", "num_steps", "schedule", "trained"))
        return predict(key, observation, actions, jnp.int32(20), jnp.int32(20), jnp.float32(5),
                       num_steps=5, hard_lock=True, schedule="exp", trained=True)
    out = jax.eval_shape(sample, trained, *cfg.model.inputs_spec(batch_size=1))
    assert out.shape == (1, 50, 32)
    print("TRAINED_RTC_CHECK_PASSED")


if __name__ == "__main__":
    main()
