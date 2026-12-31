defmodule ExMujoco.CacheTest do
  # MuJoCo's asset cache is one static of the library — `mj_getCache` answers the
  # same pointer in every call — so a test that resizes it must not run beside
  # the rest of the suite.
  use ExUnit.Case, async: false

  alias ExMujoco.Api

  describe "MuJoCo's asset cache" do
    test "is one cache: what one handle sizes, the next handle reads" do
      cache = Api.mj_getCache()
      original = Api.mj_getCacheCapacity(cache)

      # One byte more, and given back before the test ends: a bigger cache is
      # never a thing another test can trip over.
      assert Api.mj_setCacheCapacity(cache, original + 1) == original + 1
      assert Api.mj_getCacheCapacity(Api.mj_getCache()) == original + 1

      assert Api.mj_setCacheCapacity(cache, original) == original
    end

    test "holds nothing once it is cleared" do
      cache = Api.mj_getCache()

      assert Api.mj_clearCache(cache) == :ok
      assert Api.mj_getCacheSize(cache) == 0
    end

    test "answers a handle, not a pointer to decide about" do
      assert is_reference(Api.mj_getCache())
    end
  end
end
