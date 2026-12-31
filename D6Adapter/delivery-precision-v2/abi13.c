/* C11 consumer. Query the installed host only through its public ABI. */
#include <d6n/host.h>
#include <d6e/host.h>
#include <d6z/host.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "abi13.c:%d: %s\n", __LINE__, #expr); return 1; \
} } while (0)

int abi13_row(const D6JHostV2 *rows);

static int query_api(D6XApiV2 *api)
{
    const uint32_t n = sizeof *api;
    const uint32_t lengths[] = { 0, n - 1, n + 1 };
    unsigned char before[sizeof *api];
    memset(api, 0xa5, n);
    memcpy(before, api, n);
    CHECK(d6x_host_query(D6X_ABI_V2, n, NULL) == D6_INVALID);
    CHECK(d6x_host_query(0, n, api) == D6_ABI_MISMATCH);
    CHECK(!memcmp(before, api, n));
    for (size_t i = 0; i < sizeof lengths / sizeof *lengths; ++i) {
        CHECK(d6x_host_query(D6X_ABI_V2, lengths[i], api) == D6_BUFFER_SIZE);
        CHECK(!memcmp(before, api, n));
    }
    CHECK(d6x_host_query(D6X_ABI_V2, n, api) == D6_OK);
    CHECK(api->version == D6X_ABI_V2 && api->size == n);
    CHECK(api->provider_abi == D6PREP_ABI_V1 && api->max_rows == D6PREP_MAX_ROWS);
    CHECK(api->host_scalar_bytes == D6_HOST_BYTES && api->source_scalar_bytes == 4);
    CHECK(api->handle_bytes == sizeof(D6XHandle) && api->input_bytes == sizeof(D6InputV1));
    CHECK(api->batch_bytes == sizeof(D6BatchV1) && api->row_bytes == sizeof(D6RowV1));
    CHECK(api->request_bytes == sizeof(D6XRequestV2));
    CHECK(api->capability_bytes == sizeof(D6XCapabilitiesV2));
    CHECK(api->open && api->close && api->acquire && api->release && api->capabilities);
    CHECK(api->extension && api->defaults && api->prepare && api->convert);
    CHECK(api->message && api->can_unload);
    return 0;
}

/* Version 2 admits exactly one table length. Rejection must not publish a
   prefix. Guard both sides, including an extra writable byte for n + 1. */
static int probe(const D6XApiV2 *api, D6XHandle session, uint32_t id,
                 uint32_t version, uint32_t n, void *out)
{
    enum { guard = 32, capacity = 512 };
    _Alignas(max_align_t) unsigned char buf[capacity];
    unsigned char before[capacity];
    unsigned char *target = buf + guard;
    const uint32_t lengths[] = { 0, n - 1, n + 1 };
    CHECK(n <= capacity - 2 * guard);
    memset(buf, 0xa5, sizeof buf);
    memcpy(before, buf, sizeof buf);
    CHECK(api->extension(session, id, version, n, NULL) == D6_INVALID);
    CHECK(api->extension(session, id, 0, n, target) == D6_ABI_MISMATCH);
    CHECK(!memcmp(before, buf, sizeof buf));
    for (size_t i = 0; i < sizeof lengths / sizeof *lengths; ++i) {
        CHECK(api->extension(session, id, version, lengths[i], target) == D6_BUFFER_SIZE);
        CHECK(!memcmp(before, buf, sizeof buf));
    }
    CHECK(api->extension(session, id, version, n, target) == D6_OK);
    CHECK(!memcmp(before, buf, guard));
    CHECK(!memcmp(before + guard + n, target + n, capacity - guard - n));
    memcpy(out, target, n);
    return 0;
}

static int tables(const D6XApiV2 *api, D6XHandle session)
{
#define TABLE(tag, var) \
    D6##tag##HostV2 var; \
    CHECK(!probe(api, session, D6##tag##_EXT_HOST, D6##tag##_ABI_V2, sizeof var, &var)); \
    CHECK(var.version == D6##tag##_ABI_V2 && var.size == sizeof var); \
    CHECK(var.scalar_bytes == D6_HOST_BYTES)
    TABLE(N, num);
    CHECK(num.joint_bytes == sizeof(D6NJointV2) && num.batch_bytes == sizeof(D6NBatchV2));
    CHECK(num.state_bytes == sizeof(D6NStateV2));
    CHECK(num.contract && num.project && num.encode && num.decode && num.widen && num.inspect);
    TABLE(E, prep);
    CHECK(prep.input_bytes == sizeof(D6EInputV2) && prep.result_bytes == sizeof(D6EResultV2));
    CHECK(prep.info_bytes == sizeof(D6EInfoV2) && prep.create && prep.info && prep.evaluate);
    TABLE(J, rows);
    CHECK(rows.input_bytes == sizeof(D6JInputV2) && rows.result_bytes == sizeof(D6JResultV2));
    CHECK(rows.sample_bytes == sizeof(D6JSampleV2) && rows.info_bytes == sizeof(D6JInfoV2));
    CHECK(rows.max_trace == D6J_MAX_TRACE);
    CHECK(rows.create && rows.info && rows.evaluate && rows.capture && rows.read);
    TABLE(W, warm);
    CHECK(warm.trace_bytes == sizeof(D6WTraceV2) && warm.replay_bytes == sizeof(D6WReplayV2));
    CHECK(warm.configure && warm.read && warm.replay);
    TABLE(H, phases);
    CHECK(phases.trace_bytes == sizeof(D6HTraceV2) && phases.step && phases.read);
    TABLE(V, motion);
    CHECK(motion.trace_bytes == sizeof(D6VTraceV2) && motion.step && motion.read);
    TABLE(Z, spatial);
    CHECK(spatial.info_bytes == sizeof(D6ZInfoV2) && spatial.step && spatial.read);
#undef TABLE
    return abi13_row(&rows);
}

int abi13_run(const char *path, const size_t *cpp_layout, size_t count)
{
#define L(T, first, last) sizeof(T), _Alignof(T), offsetof(T, first), offsetof(T, last)
    static const size_t layout[] = {
        L(D6XApiV2, open, can_unload), L(D6NHostV2, contract, inspect),
        L(D6EHostV2, create, evaluate), L(D6JHostV2, create, read),
        L(D6WHostV2, configure, replay), L(D6HHostV2, step, read),
        L(D6VHostV2, step, read), L(D6ZHostV2, step, read),
        L(D6JInputV2, scale, rhs), L(D6JResultV2, candidate, new_linear)
    };
#undef L
    CHECK(count == sizeof layout / sizeof *layout);
    for (size_t i = 0; i < count; ++i) {
        if (layout[i] != cpp_layout[i]) {
            fprintf(stderr, "layout[%zu]: C=%zu C++=%zu\n", i, layout[i], cpp_layout[i]);
            return 1;
        }
    }
    D6XApiV2 api;
    CHECK(!query_api(&api));
    CHECK(strlen(path) < 4096);
    for (int pass = 0; pass < 2; ++pass) {
        D6XHandle module = 0, session = 0;
        CHECK(api.open(path, (uint32_t)strlen(path), &module) == D6_OK);
        CHECK(api.acquire(module, D6X_ADVANCED, &session) == D6_OK);
        CHECK(api.can_unload() == D6_BUSY);
        const int failed = tables(&api, session);
        CHECK(api.release(session) == D6_OK);
        D6ZHostV2 stale;
        unsigned char before[sizeof stale];
        memset(&stale, 0xa5, sizeof stale);
        memcpy(before, &stale, sizeof stale);
        CHECK(api.extension(session, D6Z_EXT_HOST, D6Z_ABI_V2, sizeof stale, &stale) == D6X_STALE);
        CHECK(!memcmp(before, &stale, sizeof stale));
        CHECK(api.close(module) == D6_OK && api.can_unload() == D6_OK);
        CHECK(!failed);
    }
    printf("ABI13 host=%u source=%u tables=NEJWHVZ cycles=2 C11/C++17 OK\n",
           api.host_scalar_bytes, api.source_scalar_bytes);
    return 0;
}
