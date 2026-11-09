import json
import math
import random

import numpy as np


class Standardizer:

    def __init__(self, mean=None, std=None):
        self.mean = np.array(mean) if mean is not None else None
        self.std = np.array(std) if std is not None else None

    def fit(self, x):
        self.mean = x.mean(axis=0)
        self.std = x.std(axis=0)
        self.std[self.std < 1e-8] = 1.0
        return self

    def transform(self, x):
        return (x - self.mean) / self.std

    def to_dict(self):
        return {'mean': self.mean.tolist(), 'std': self.std.tolist()}

    @classmethod
    def from_dict(cls, data):
        return cls(data['mean'], data['std'])


class RidgeRegressor:

    def __init__(self, alpha=1.0):
        self.alpha = alpha
        self.weights = None
        self.bias = 0.0

    def fit(self, x, y):
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        self.bias = float(y.mean())
        centered = y - self.bias
        gram = x.T @ x + self.alpha * np.eye(x.shape[1])
        self.weights = np.linalg.solve(gram, x.T @ centered)
        return self

    def predict(self, x):
        x = np.atleast_2d(np.asarray(x, dtype=float))
        return x @ self.weights + self.bias

    def to_dict(self):
        return {'weights': self.weights.tolist(), 'bias': self.bias, 'alpha': self.alpha}

    @classmethod
    def from_dict(cls, data):
        model = cls(data.get('alpha', 1.0))
        model.weights = np.array(data['weights'])
        model.bias = data['bias']
        return model


class RegressionTree:

    def __init__(self, max_depth=5, min_leaf=4, max_thresholds=12):
        self.max_depth = max_depth
        self.min_leaf = min_leaf
        self.max_thresholds = max_thresholds
        self.root = None

    def fit(self, x, y):
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        self.root = self._build(x, y, 0)
        return self

    def _build(self, x, y, depth):
        if depth >= self.max_depth or len(y) < 2 * self.min_leaf:
            return {'value': float(y.mean()), 'leaf': True}
        best = None
        for feature in range(x.shape[1]):
            values = np.unique(x[:, feature])
            if len(values) < 2:
                continue
            if len(values) > self.max_thresholds:
                indices = np.linspace(1, len(values) - 1, self.max_thresholds, dtype=int)
                thresholds = (values[indices - 1] + values[indices]) / 2.0
            else:
                thresholds = (values[:-1] + values[1:]) / 2.0
            for threshold in thresholds:
                left_mask = x[:, feature] <= threshold
                if left_mask.sum() < self.min_leaf or (~left_mask).sum() < self.min_leaf:
                    continue
                left_y = y[left_mask]
                right_y = y[~left_mask]
                sse = ((left_y - left_y.mean()) ** 2).sum() + \
                      ((right_y - right_y.mean()) ** 2).sum()
                if best is None or sse < best[0]:
                    best = (sse, feature, float(threshold))
        if best is None:
            return {'value': float(y.mean()), 'leaf': True}
        _, feature, threshold = best
        mask = x[:, feature] <= threshold
        return {
            'leaf': False,
            'feature': feature,
            'threshold': threshold,
            'left': self._build(x[mask], y[mask], depth + 1),
            'right': self._build(x[~mask], y[~mask], depth + 1),
        }

    def _predict_one(self, node, row):
        while not node['leaf']:
            if row[node['feature']] <= node['threshold']:
                node = node['left']
            else:
                node = node['right']
        return node['value']

    def predict(self, x):
        x = np.atleast_2d(np.asarray(x, dtype=float))
        return np.array([self._predict_one(self.root, row) for row in x])

    def to_dict(self):
        return {'root': self.root, 'max_depth': self.max_depth,
                'min_leaf': self.min_leaf}

    @classmethod
    def from_dict(cls, data):
        model = cls(data.get('max_depth', 5), data.get('min_leaf', 4))
        model.root = data['root']
        return model


class RandomForest:

    def __init__(self, n_trees=25, max_depth=5, min_leaf=4, seed=7):
        self.n_trees = n_trees
        self.max_depth = max_depth
        self.min_leaf = min_leaf
        self.seed = seed
        self.trees = []

    def fit(self, x, y):
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        rng = random.Random(self.seed)
        self.trees = []
        for _ in range(self.n_trees):
            indices = [rng.randrange(len(y)) for _ in range(len(y))]
            tree = RegressionTree(self.max_depth, self.min_leaf)
            tree.fit(x[indices], y[indices])
            self.trees.append(tree)
        return self

    def predict(self, x):
        predictions = np.array([tree.predict(x) for tree in self.trees])
        return predictions.mean(axis=0)

    def to_dict(self):
        return {'trees': [tree.to_dict() for tree in self.trees],
                'max_depth': self.max_depth, 'min_leaf': self.min_leaf,
                'seed': self.seed}

    @classmethod
    def from_dict(cls, data):
        model = cls(len(data['trees']), data.get('max_depth', 5),
                    data.get('min_leaf', 4), data.get('seed', 7))
        model.trees = [RegressionTree.from_dict(item) for item in data['trees']]
        return model


def evaluate(y_true, y_pred):
    y_true = np.asarray(y_true, dtype=float)
    y_pred = np.asarray(y_pred, dtype=float)
    errors = y_true - y_pred
    mae = float(np.abs(errors).mean())
    rmse = float(math.sqrt((errors ** 2).mean()))
    variance = ((y_true - y_true.mean()) ** 2).sum()
    r2 = float(1.0 - (errors ** 2).sum() / variance) if variance > 1e-9 else 0.0
    correct = 0
    total = 0
    for i in range(len(y_true)):
        for j in range(i + 1, len(y_true)):
            if abs(y_true[i] - y_true[j]) < 0.08:
                continue
            total += 1
            if (y_true[i] > y_true[j]) == (y_pred[i] > y_pred[j]):
                correct += 1
    rank = float(correct / total) if total > 0 else 0.5
    return {'mae': mae, 'rmse': rmse, 'r2': r2, 'rank_accuracy': rank}


def kfold_indices(n, k, seed=3):
    rng = random.Random(seed)
    indices = list(range(n))
    rng.shuffle(indices)
    folds = [[] for _ in range(k)]
    for position, index in enumerate(indices):
        folds[position % k].append(index)
    return folds


class CostModel:

    def __init__(self, feature_names, standardizer, estimator, metrics=None,
                 model_type='ridge'):
        self.feature_names = feature_names
        self.standardizer = standardizer
        self.estimator = estimator
        self.metrics = metrics or {}
        self.model_type = model_type

    def predict_cost_per_meter(self, features):
        vector = np.array([[float(features[name]) for name in self.feature_names]])
        scaled = self.standardizer.transform(vector)
        value = float(self.estimator.predict(scaled)[0])
        return float(np.clip(value, 0.5, 30.0))

    def predict(self, features):
        cost_per_meter = self.predict_cost_per_meter(features)
        predicted_cost = cost_per_meter * max(float(features['path_len']), 0.1)
        passability = 1.0 / (1.0 + cost_per_meter)
        return {'cost_per_meter': cost_per_meter,
                'predicted_cost': predicted_cost,
                'passability': passability}

    def to_dict(self):
        return {
            'feature_names': self.feature_names,
            'standardizer': self.standardizer.to_dict(),
            'estimator': self.estimator.to_dict(),
            'metrics': self.metrics,
            'model_type': self.model_type,
        }

    @classmethod
    def from_dict(cls, data):
        model_type = data.get('model_type', 'ridge')
        if model_type == 'ridge':
            estimator = RidgeRegressor.from_dict(data['estimator'])
        elif model_type == 'tree':
            estimator = RegressionTree.from_dict(data['estimator'])
        elif model_type == 'forest':
            estimator = RandomForest.from_dict(data['estimator'])
        else:
            raise ValueError(f'unknown model type {model_type}')
        return cls(data['feature_names'], Standardizer.from_dict(data['standardizer']),
                   estimator, data.get('metrics', {}), model_type)

    @classmethod
    def load(cls, path):
        with open(path, 'r') as handle:
            return cls.from_dict(json.load(handle))

    def save(self, path):
        with open(path, 'w') as handle:
            json.dump(self.to_dict(), handle, indent=2)
