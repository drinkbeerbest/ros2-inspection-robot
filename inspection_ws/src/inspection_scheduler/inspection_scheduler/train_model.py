import argparse
import csv
import json
import os

import numpy as np

from inspection_scheduler.map_features import FEATURE_NAMES
from inspection_scheduler.model import (
    CostModel, RandomForest, RegressionTree, RidgeRegressor, Standardizer,
    evaluate, kfold_indices)


def load_rows(path):
    with open(path, 'r') as handle:
        rows = list(csv.DictReader(handle))
    samples = [row for row in rows if row.get('status') == 'succeeded']
    samples = [row for row in samples if float(row.get('travel_time', 0)) > 0.5]
    x = np.array([[float(row[name]) for name in FEATURE_NAMES] for row in samples])
    labels = np.array([
        float(row['travel_time']) / max(float(row['path_len']), 0.1)
        for row in samples])
    return samples, x, labels


def cross_validate(x, labels, model_kind, folds):
    predictions = np.zeros(len(labels))
    for fold in folds:
        test = np.array(fold)
        train = np.array([i for i in range(len(labels)) if i not in set(fold)])
        if len(train) < 4:
            predictions[test] = labels.mean()
            continue
        standardizer = Standardizer().fit(x[train])
        if model_kind == 'ridge':
            estimator = RidgeRegressor(alpha=1.0)
        elif model_kind == 'tree':
            estimator = RegressionTree(max_depth=3, min_leaf=3)
        else:
            estimator = RandomForest(n_trees=25, max_depth=3, min_leaf=3)
        estimator.fit(standardizer.transform(x[train]), labels[train])
        predictions[test] = estimator.predict(standardizer.transform(x[test]))
    return evaluate(labels, predictions)


def build_model(kind):
    if kind == 'ridge':
        return RidgeRegressor(alpha=1.0)
    if kind == 'tree':
        return RegressionTree(max_depth=3, min_leaf=3)
    return RandomForest(n_trees=25, max_depth=3, min_leaf=3)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--csv', required=True)
    parser.add_argument('--out', default='models/cost_model.json')
    parser.add_argument('--report', default='models/model_report.json')
    args = parser.parse_args()

    samples, x, labels = load_rows(args.csv)
    if len(samples) < 8:
        raise SystemExit(f'not enough samples: {len(samples)}')

    folds = kfold_indices(len(samples), min(5, len(samples)))
    results = {}
    for kind in ('ridge', 'tree', 'forest'):
        results[kind] = cross_validate(x, labels, kind, folds)
        print(kind, json.dumps(results[kind], indent=2))

    best_kind = min(results, key=lambda key: results[key]['rmse'])
    standardizer = Standardizer().fit(x)
    estimator = build_model(best_kind)
    estimator.fit(standardizer.transform(x), labels)
    model = CostModel(FEATURE_NAMES, standardizer, estimator,
                      results[best_kind], best_kind)
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    model.save(args.out)

    report = {
        'samples': len(samples),
        'label': 'travel_time_per_meter',
        'features': FEATURE_NAMES,
        'cv': results,
        'selected': best_kind,
        'source_csv': os.path.abspath(args.csv),
    }
    with open(args.report, 'w') as handle:
        json.dump(report, handle, indent=2)
    print(f'selected {best_kind}, model saved to {args.out}')
    print(json.dumps(results[best_kind], indent=2))


if __name__ == '__main__':
    main()
