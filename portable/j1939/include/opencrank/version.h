/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file version.h
 * @brief open-crank's version, as numbers and as a string. Part of the API
 *        (docs/api.md): from 1.0.0 the version follows Semantic Versioning
 *        2.0.0 over that API. tools/check_api.py checks it against the
 *        CHANGELOG.
 */

#ifndef OPEN_CRANK_VERSION_H
#define OPEN_CRANK_VERSION_H

#define OC_VERSION_MAJOR 1U        /**< major version */
#define OC_VERSION_MINOR 3U        /**< minor version */
#define OC_VERSION_PATCH 0U        /**< patch version */
#define OC_VERSION_STRING "1.3.0" /**< the version as text */

/** @brief The version as one number, major * 10000 + minor * 100 + patch, for \#if comparisons. */
#define OC_VERSION_NUMBER ((OC_VERSION_MAJOR * 10000U) + (OC_VERSION_MINOR * 100U) + OC_VERSION_PATCH)

#endif /* OPEN_CRANK_VERSION_H */
